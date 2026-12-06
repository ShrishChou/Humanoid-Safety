"""APEX walk (apex-humanoid/APEX-humanoid, checkpoints/walk.pt, task Isaac-G1-Velocity-Walk).

Contract, from source/extensions/.../config/g1/g1_walk_cfg.py and mdp/ at commit e606ff71:
  control 50 Hz (sim dt 0.005, decimation 4); 29-joint articulation in Isaac Lab order (APEX_JOINTS);
  actions: 12 leg joints (hip pitch/roll/yaw, knee, ankle pitch/roll), target = default + 0.25 * a
           (clip +-100); the other 17 joints are held at their defaults by the same PD;
  observation: 6-frame history per term, term-major, oldest first, filled with the first frame after
           reset: base ang vel (body) 3, projected gravity 3, command (vx*2, vy*2, wz*0.25) 3,
           joint pos - default 29, joint vel 29, last *processed* action (absolute targets) 29,
           phase (sin, cos of t/0.65, zero when |vx|,|vy| < 0.1) 2  -> 6 x 98 = 588;
  PD (IdealPD, explicit torque): legs kp 100 (knee 150) kd 4 (knee 5); waist kp 100 kd 4; ankles kp 40
           kd 2; arms per joint; armature 0.01; effort limits per joint.
Training noise and domain randomization are not reproduced (clean evaluation).
"""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np

from hsafe.controllers import Gains, apply_gains, body_frame_ang_vel

CKPT = Path.home() / "ext/APEX-humanoid/checkpoints/walk.pt"
APEX_JOINTS = [
  "left_hip_pitch_joint", "right_hip_pitch_joint", "waist_yaw_joint",
  "left_hip_roll_joint", "right_hip_roll_joint", "waist_roll_joint",
  "left_hip_yaw_joint", "right_hip_yaw_joint", "waist_pitch_joint",
  "left_knee_joint", "right_knee_joint", "left_shoulder_pitch_joint", "right_shoulder_pitch_joint",
  "left_ankle_pitch_joint", "right_ankle_pitch_joint", "left_shoulder_roll_joint", "right_shoulder_roll_joint",
  "left_ankle_roll_joint", "right_ankle_roll_joint", "left_shoulder_yaw_joint", "right_shoulder_yaw_joint",
  "left_elbow_joint", "right_elbow_joint", "left_wrist_roll_joint", "right_wrist_roll_joint",
  "left_wrist_pitch_joint", "right_wrist_pitch_joint", "left_wrist_yaw_joint", "right_wrist_yaw_joint"]
LEG_PATTERN = re.compile(r".*(hip|ankle|knee).*")
HIST = 6
PERIOD = 0.65


def _pick(table: list, name: str) -> float:
  for pat, v in table:
    if re.fullmatch(pat, name):
      return v
  raise KeyError(name)


def gains() -> Gains:
  kp = [(r".*_hip_(yaw|roll|pitch)_joint", 100.0), (r".*_knee_joint", 150.0), (r"waist_.*", 100.0),
        (r".*_ankle_.*", 40.0), (r".*_shoulder_(pitch|roll)_joint", 100.0), (r".*_shoulder_yaw_joint", 50.0),
        (r".*_elbow_joint", 50.0), (r".*_wrist_.*", 100.0)]
  kd = [(r".*_hip_.*", 4.0), (r".*_knee_joint", 5.0), (r"waist_.*", 4.0), (r".*_ankle_.*", 2.0),
        (r".*_shoulder_(pitch|roll)_joint", 4.0), (r".*_shoulder_yaw_joint", 2.5), (r".*_elbow_joint", 2.5),
        (r".*_wrist_.*", 4.0)]
  eff = [(r".*_hip_.*", 88.0), (r".*_knee_joint", 139.0), (r"waist_roll_joint", 50.0), (r"waist_yaw_joint", 88.0),
         (r"waist_pitch_joint", 50.0), (r".*_ankle_.*", 50.0), (r".*_wrist_(pitch|yaw)_joint", 5.0),
         (r".*_(shoulder|elbow|wrist)_.*", 25.0)]
  return Gains(kp={n: _pick(kp, n) for n in APEX_JOINTS}, kd={n: _pick(kd, n) for n in APEX_JOINTS},
               effort={n: _pick(eff, n) for n in APEX_JOINTS}, armature={n: 0.01 for n in APEX_JOINTS})


def default_pos() -> np.ndarray:
  d = np.zeros(len(APEX_JOINTS))
  for i, n in enumerate(APEX_JOINTS):
    if n.endswith("hip_pitch_joint"):
      d[i] = -0.1
    elif n.endswith("knee_joint"):
      d[i] = 0.3
    elif n.endswith("ankle_pitch_joint"):
      d[i] = -0.2
  return d


class ApexWalk:
  """RECOVERY-mode controller for G1Sim. `command` = (vx, vy, wz) in the body yaw frame."""

  name = "apex_walk"

  def __init__(self, sim, ckpt: Path = CKPT):
    import torch
    self.torch = torch
    self.net = torch.jit.load(str(ckpt), map_location="cpu").eval()
    self.sim = sim
    names = sim.io.meta.joint_names
    self.to_harness = np.array([APEX_JOINTS.index(n) for n in names])      # apex index for each harness joint
    self.from_harness = np.array([names.index(n) for n in APEX_JOINTS])    # harness index for each apex joint
    self.legs = np.array([i for i, n in enumerate(APEX_JOINTS) if LEG_PATTERN.fullmatch(n)])
    self.default = default_pos()
    self.command = np.zeros(3)
    self.heading = None          # if set: wz from heading error, as UniformVelocityCommand(heading_command=True)
    self.applied_gains = None
    self.hist = None
    self.t0 = 0.0
    self.processed = self.default.copy()

  def start(self, command=(0.0, 0.0, 0.0), set_pose: bool = False) -> None:
    """Take over: apply APEX gains, reset history and clock (episode starts now)."""
    s = self.sim
    self.applied_gains = apply_gains(s, gains())
    if set_pose:
      s.d.qpos[s.io.qadr] = self.default[self.to_harness]
      s.d.qvel[s.io.vadr] = 0.0
    self.command = np.asarray(command, float)
    self.hist = None
    self.t0 = s.t
    self.processed = self.default.copy()
    s.exec.interrupt(s.t, self.name)
    s.recovery = self
    s.pre_substep_hooks = []

  def _yaw(self) -> float:
    q = self.sim.d.qpos[self.sim.io.root_q + 3:self.sim.io.root_q + 7]
    return float(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))

  def _frame(self) -> list:
    s = self.sim
    if self.heading is not None:      # Isaac Lab: wz = clip(stiffness * wrap(heading - yaw), +-1), stiffness 0.5
      err = (self.heading - self._yaw() + np.pi) % (2 * np.pi) - np.pi
      self.command[2] = float(np.clip(0.5 * err, -1.0, 1.0))
    q = s.d.qpos[s.io.qadr][self.from_harness]
    dq = s.d.qvel[s.io.vadr][self.from_harness]
    t = s.t - self.t0
    ph = (t % PERIOD) / PERIOD
    phase = np.array([np.sin(2 * np.pi * ph), np.cos(2 * np.pi * ph)])
    if np.all(np.abs(self.command[:2]) < 0.1):
      phase[:] = 0.0
    cmd = np.array([self.command[0] * 2, self.command[1] * 2, self.command[2] * 0.25])
    return [body_frame_ang_vel(s), s.io.projected_gravity(s.d), cmd, q - self.default, dq, self.processed.copy(), phase]

  def __call__(self, sim) -> np.ndarray:
    f = self._frame()
    if self.hist is None:
      self.hist = [[x.copy() for _ in range(HIST)] for x in f]
    else:
      for h, x in zip(self.hist, f):
        h.pop(0)
        h.append(x)
    obs = np.concatenate([np.concatenate(h) for h in self.hist]).astype(np.float32)
    with self.torch.no_grad():
      a = self.net(self.torch.from_numpy(obs)[None])[0].numpy().astype(np.float64)
    a = np.clip(a, -100, 100)
    proc = self.default.copy()
    proc[self.legs] += 0.25 * a
    self.processed = proc
    q_h = proc[self.to_harness]
    sim._q_applied = q_h.copy()
    return q_h
