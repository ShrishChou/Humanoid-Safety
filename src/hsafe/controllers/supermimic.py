"""SuperMimic LAFAN1 tracker (pantelismanouselis/g1-supermimic-lafan1, checkpoint 40000), CPU MuJoCo.

Runs the released policy with the fork's own motion, observation, reward and termination code
(~/ext/supermimic at the compatible commit 2e264eaf, source hashes checked against config.json), so
only the physics stepping is ours. Two physical models:

  native_model()   the release's own robot: g1_29dof.xml built from the pinned URDF with MuJoCo 3.15
                   (byte-identical to the published hash), BeyondMimic actuators (kp = armature w^2,
                   kd = 2 zeta armature w, w = 2 pi 10 Hz, zeta 2; effort limits; armature), timestep
                   0.005 s x 4 substeps, implicitfast, pyramidal cone, friction 1.0, robot-ground
                   contact only (their simulator disables self-collision). Differences from native:
                   MuJoCo C instead of MuJoCo-Warp inside Newton, fp32 instead of bf16 autocast.
  the harness model (G1 + Dex3) via SuperMimicController, an embodiment shift (labelled).

Evaluation follows supermimic/evaluate.py: each clip from its first frame, reset to the reference
state, history filled with the first observation, deterministic actions, normalized return =
return / ((clip_len - 1) * MAX_STEP_REWARD), failure = their termination (pelvis height error
> 0.25 m or tilt error > 0.8).
"""

from __future__ import annotations

import sys
import types
from pathlib import Path
from unittest import mock

import mujoco
import numpy as np

SM_ROOT = Path.home() / "ext/supermimic"
CKPT_DIR = SM_ROOT / "checkpoints/g1-lafan1-040000"
MOTION_DIR = SM_ROOT / "data/lafan1_g1"
_SM = None


def sm():
  """Import the fork's package (pure torch + mujoco parts) with Isaac Lab stubbed out."""
  global _SM
  if _SM is None:
    for name in ("isaaclab", "isaaclab.sim", "isaaclab.actuators", "isaaclab.assets"):
      sys.modules.setdefault(name, mock.MagicMock(name=name))
    sys.path.insert(0, str(SM_ROOT))
    import supermimic.kinematics as kinematics
    import supermimic.mdp as mdp
    import supermimic.motion as motion
    import supermimic.networks as networks
    import supermimic.robot as robot
    _SM = types.SimpleNamespace(kinematics=kinematics, mdp=mdp, motion=motion, networks=networks, robot=robot)
  return _SM


def load_policy(device: str = "cpu"):
  import torch
  S = sm()
  t = np.load(CKPT_DIR / "policy_npz_from_safetensors.npz")
  pi = S.networks.Policy(S.mdp.OBS_DIM, 73 * 10, hist=10).to(device)
  pi.load_state_dict({k: torch.from_numpy(t[k]) for k in t.files})
  pi.eval()
  return pi


def actuator_table():
  """name -> (kp, kd, effort, armature) from the fork's robot.py (BeyondMimic actuator model)."""
  S = sm()
  r = S.robot
  out = {}
  for n in r.G1_JOINT_NAMES:
    effort, _, arm = r.motor_of(n)
    out[n] = (r._kp(arm), r._kd(arm), effort, arm)
  return out


def native_model() -> mujoco.MjModel:
  S = sm()
  spec = mujoco.MjSpec.from_file(S.robot.MJCF_PATH)
  spec.option.timestep = 0.005
  spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
  spec.option.cone = mujoco.mjtCone.mjCONE_PYRAMIDAL
  for g in spec.geoms:
    if g.contype or g.conaffinity:
      g.contype, g.conaffinity = 2, 1          # robot-ground only: no self-collision
      g.friction[0] = 1.0
  fl = spec.worldbody.add_geom()
  fl.name = "terrain"
  fl.type = mujoco.mjtGeom.mjGEOM_PLANE
  fl.size = [0, 0, 0.05]
  fl.contype, fl.conaffinity = 1, 2
  fl.friction = [1.0, 0.005, 0.0001]
  for n, (kp, kd, eff, arm) in actuator_table().items():
    j = spec.joint(n)
    j.armature = arm
    a = spec.add_actuator()
    a.name = n
    a.target = n
    a.trntype = mujoco.mjtTrn.mjTRN_JOINT
    a.set_to_position(kp=kp, kv=kd)
    a.forcerange = [-eff, eff]
    a.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
  return spec.compile()


class NativeRunner:
  """Clip evaluation on the release's own model (see module docstring)."""

  def __init__(self, device: str = "cpu"):
    import torch
    torch.set_num_threads(1)
    self.torch = torch
    S = sm()
    self.S = S
    self.kin = S.kinematics.G1Kinematics(device)
    self.motion = S.motion.MotionLib.from_dir(str(MOTION_DIR), self.kin, device)
    self.default_q = torch.tensor(S.robot.default_joint_pos_list())
    self.mdp = S.mdp.MDP(self.kin, self.motion, self.default_q)
    self.alpha = torch.tensor([S.robot.action_scale(n) for n in S.robot.G1_JOINT_NAMES])
    self.pi = load_policy(device)
    self.m = native_model()
    self.d = mujoco.MjData(self.m)
    names = S.robot.G1_JOINT_NAMES
    jid = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
    self.qadr = np.array([self.m.jnt_qposadr[j] for j in jid])
    self.vadr = np.array([self.m.jnt_dofadr[j] for j in jid])
    self.act = np.array([mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in names])
    self.xi = torch.zeros(1, 33)
    self.xi[:, 0] = 1.0

  def state(self):
    t, d = self.torch, self.d
    p = t.tensor(d.qpos[0:3], dtype=t.float32)[None]
    quat = t.tensor(d.qpos[3:7], dtype=t.float32)[None]
    R = self.S.mdp.quat_to_mat(quat)
    v = t.tensor(d.qvel[0:3], dtype=t.float32)[None]
    w = (R[0] @ t.tensor(d.qvel[3:6], dtype=t.float32))[None]            # body -> world
    q = t.tensor(d.qpos[self.qadr], dtype=t.float32)[None]
    qd = t.tensor(d.qvel[self.vadr], dtype=t.float32)[None]
    return (p, R, v, w, q, qd)

  def reset(self, f: int):
    t, d, m = self.torch, self.d, self.m
    mujoco.mj_resetData(m, d)
    p, R, v, w, q, qd = (x[0] for x in self.motion.ref_state(t.tensor([f])))
    q = t.clamp(q, self.kin.q_lo, self.kin.q_hi)
    d.qpos[0:3] = p.numpy()
    d.qpos[3:7] = self.S.mdp.mat_to_quat(R[None])[0].numpy()            # wxyz
    d.qvel[0:3] = v.numpy()
    d.qvel[3:6] = (R.T @ w).numpy()
    d.qpos[self.qadr] = q.numpy()
    d.qvel[self.vadr] = qd.numpy()
    d.ctrl[self.act] = q.numpy()
    mujoco.mj_forward(m, d)

  def run_clip(self, c: int, max_steps: int | None = None, on_step=None) -> dict:
    t, mo = self.torch, self.motion
    f = int(mo.clip_start[c])
    end = int(mo.clip_end[c])
    self.reset(f)
    a_prev = t.zeros(1, 29)
    hist = None
    ret, steps, failed = 0.0, 0, False
    with t.no_grad():
      while True:
        S = self.state()
        o = self.mdp.obs(S, a_prev, self.xi, t.tensor([f]))
        hist = o.unsqueeze(1).repeat(1, 10, 1) if hist is None else t.cat((hist[:, 1:], o.unsqueeze(1)), 1)
        a = self.pi(hist, mo.goal(t.tensor([f]), 10))
        target = self.default_q + self.alpha * a[0]
        self.d.ctrl[self.act] = target.numpy()
        for _ in range(4):
          mujoco.mj_step(self.m, self.d)
        S1 = self.state()
        r = float(self.mdp.reward(S1, t.tensor([f + 1]), a, a_prev)[0])
        term = bool(self.mdp.termination(S1, t.tensor([f + 1]))[0])
        if on_step is not None:
          on_step(self, f, a)
        ret += r
        steps += 1
        a_prev = a.clone()
        f += 1
        if term:
          failed = True
          break
        if f >= end or (max_steps and steps >= max_steps):
          break
    norm = ret / ((int(mo.clip_len[c]) - 1) * self.S.mdp.MAX_STEP_REWARD)
    return dict(clip=mo.names[c], norm_return=norm, failed=failed, steps=steps, clip_len=int(mo.clip_len[c]))


class SuperMimicController:
  """SuperMimic inside G1Sim (RECOVERY-mode controller) on the harness model (G1 + Dex3): an
  embodiment shift from the release's own robot. The harness actuators already equal the
  BeyondMimic model the policy was trained with (checked joint by joint); `start` re-applies them.
  Tracks one clip from frame `f0`; holds the clip's last frame after it ends. Records per-step
  tracking reward and the fork's termination test (`self.terminated`)."""

  name = "supermimic"

  def __init__(self, sim, core: "NativeRunner"):
    self.sim, self.c = sim, core
    import torch
    self.torch = torch
    names = core.S.robot.G1_JOINT_NAMES
    assert list(sim.io.meta.joint_names) == list(names), "harness joint order differs from G1_JOINT_NAMES"
    self.ret, self.steps, self.terminated = 0.0, 0, False

  def start(self, clip: int, f0: int | None = None, place: bool = True) -> None:
    from hsafe.controllers import Gains, apply_gains
    t, s, c = self.torch, self.sim, self.c
    tab = actuator_table()
    apply_gains(s, Gains(kp={n: v[0] for n, v in tab.items()}, kd={n: v[1] for n, v in tab.items()},
                         effort={n: v[2] for n, v in tab.items()}, armature={n: v[3] for n, v in tab.items()}))
    self.clip = clip
    self.f = int(c.motion.clip_start[clip]) if f0 is None else int(f0)
    self.end = int(c.motion.clip_end[clip])
    if place:
      p, R, v, w, q, qd = (x[0] for x in c.motion.ref_state(t.tensor([self.f])))
      q = t.clamp(q, c.kin.q_lo, c.kin.q_hi)
      d, io = s.d, s.io
      d.qpos[io.root_q:io.root_q + 3] = p.numpy()
      d.qpos[io.root_q + 3:io.root_q + 7] = c.S.mdp.mat_to_quat(R[None])[0].numpy()
      d.qvel[io.root_v:io.root_v + 3] = v.numpy()
      d.qvel[io.root_v + 3:io.root_v + 6] = (R.T @ w).numpy()
      d.qpos[io.qadr] = q.numpy()
      d.qvel[io.vadr] = qd.numpy()
      d.ctrl[io.act] = q.numpy()
      mujoco.mj_forward(s.m, d)
    self.a_prev = t.zeros(1, 29)
    self.hist = None
    self.ret, self.steps, self.terminated = 0.0, 0, False
    s.exec.interrupt(s.t, self.name)
    s.recovery = self
    s.pre_substep_hooks = []

  def state(self):
    t, d, io = self.torch, self.sim.d, self.sim.io
    p = t.tensor(d.qpos[io.root_q:io.root_q + 3], dtype=t.float32)[None]
    R = self.c.S.mdp.quat_to_mat(t.tensor(d.qpos[io.root_q + 3:io.root_q + 7], dtype=t.float32)[None])
    v = t.tensor(d.qvel[io.root_v:io.root_v + 3], dtype=t.float32)[None]
    w = (R[0] @ t.tensor(d.qvel[io.root_v + 3:io.root_v + 6], dtype=t.float32))[None]
    q = t.tensor(d.qpos[io.qadr], dtype=t.float32)[None]
    qd = t.tensor(d.qvel[io.vadr], dtype=t.float32)[None]
    return (p, R, v, w, q, qd)

  def __call__(self, sim) -> np.ndarray:
    t, c = self.torch, self.c
    S = self.state()
    if self.steps > 0:                               # score the transition that just happened
      f1 = t.tensor([min(self.f, self.end)])
      self.ret += float(c.mdp.reward(S, f1, self.a_last, self.a_prev_last)[0])
      self.terminated = self.terminated or bool(c.mdp.termination(S, f1)[0])
    fr = t.tensor([min(self.f, self.end)])
    with t.no_grad():
      o = c.mdp.obs(S, self.a_prev, c.xi, fr)
      self.hist = o.unsqueeze(1).repeat(1, 10, 1) if self.hist is None else t.cat((self.hist[:, 1:], o.unsqueeze(1)), 1)
      a = c.pi(self.hist, c.motion.goal(fr, 10))
    target = (c.default_q + c.alpha * a[0]).numpy().astype(np.float64)
    self.a_prev_last, self.a_last = self.a_prev.clone(), a.clone()
    self.a_prev = a.clone()
    self.f += 1
    self.steps += 1
    sim._q_applied = target.copy()
    return target

  def norm_return(self) -> float:
    return self.ret / ((int(self.c.motion.clip_len[self.clip]) - 1) * self.c.S.mdp.MAX_STEP_REWARD)
