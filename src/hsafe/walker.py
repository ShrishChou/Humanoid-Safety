"""Nominal walker: an mjlab-exported ONNX velocity policy driven from CPU MuJoCo.

The ONNX metadata is the deployment contract (joint order, default pose, action scale, PD gains,
observation term order). Everything is mapped by joint *name*, never by index, because mjlab orders
actuators by actuator group while the policy uses kinematic-tree joint order.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[2]
SUMO_POLICY = Path.home() / "ext/sumo/g1_extensions/policy/g1_velocity_policy.onnx"

# Observation terms the CPU harness can build, with their widths (nj = number of joints).
# The ONNX metadata's `observation_names` fixes their order.
OBS_DIMS = {"base_lin_vel": lambda nj: 3, "base_ang_vel": lambda nj: 3,
            "projected_gravity": lambda nj: 3, "joint_pos": lambda nj: nj, "joint_vel": lambda nj: nj,
            "actions": lambda nj: nj, "command": lambda nj: 3, "phase": lambda nj: 2,
            "hand_pose_cmd_left": lambda nj: 3, "hand_pose_cmd_right": lambda nj: 3,
            "person_rel": lambda nj: 3}     # walker A: nearest person (dx, dy) in pelvis yaw frame + flag
GAIT_PERIOD = 0.6     # s, g1_base phase observation (G1-Force-Movement); unused by the SUMO walker


def _floats(s: str) -> np.ndarray:
  return np.array([float(x) for x in s.split(",")], dtype=np.float64)


@dataclass
class WalkerMeta:
  joint_names: list[str]
  default_pos: np.ndarray
  action_scale: np.ndarray
  kp: np.ndarray
  kd: np.ndarray
  obs_names: list[str]
  run_path: str


class OnnxWalker:
  """Stateless MLP policy (the only controller state is the previous action, held by the caller)."""

  def __init__(self, path: Path = SUMO_POLICY):
    self.path = Path(path)
    so = ort.SessionOptions()
    so.intra_op_num_threads = 1
    so.inter_op_num_threads = 1
    self.sess = ort.InferenceSession(str(path), so, providers=["CPUExecutionProvider"])
    md = self.sess.get_modelmeta().custom_metadata_map
    self.meta = WalkerMeta(
      joint_names=md["joint_names"].split(","),
      default_pos=_floats(md["default_joint_pos"]),
      action_scale=_floats(md["action_scale"]),
      kp=_floats(md["joint_stiffness"]),
      kd=_floats(md["joint_damping"]),
      obs_names=md["observation_names"].split(","),
      run_path=md.get("run_path", "?"),
    )
    # scene the policy was trained in (assets/<scene>); SUMO's file predates this key -> g1_flat
    self.scene = md.get("scene", "g1_flat")
    # deployment filter the walker was trained with (e.g. "ema:0.6:raw"), applied by G1Sim
    f = md.get("action_filter", "")
    self.filter_alpha = float(f.split(":")[1]) if f.startswith("ema:") else None
    unknown = [n for n in self.meta.obs_names if n not in OBS_DIMS]
    assert not unknown, f"harness cannot build observation terms {unknown}"
    self.nj = len(self.meta.joint_names)
    self.in_name = self.sess.get_inputs()[0].name
    self.obs_dim = self.sess.get_inputs()[0].shape[1]
    assert self.obs_dim == sum(OBS_DIMS[n](self.nj) for n in self.meta.obs_names), \
        f"obs dim {self.obs_dim} != sum of {self.meta.obs_names}"
    self.uses_hands = "hand_pose_cmd_left" in self.meta.obs_names

  def __call__(self, obs: np.ndarray) -> np.ndarray:
    out = self.sess.run(None, {self.in_name: obs.astype(np.float32)[None]})[0][0]
    return out.astype(np.float64)


class RobotIO:
  """Index maps between the policy's joint order and a compiled MjModel (robot prefixed 'robot/')."""

  def __init__(self, m: mujoco.MjModel, meta: WalkerMeta, prefix: str = "robot/"):
    self.m = m
    jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, prefix + n) for n in meta.joint_names]
    assert min(jid) >= 0, "policy joint missing from model"
    self.qadr = np.array([m.jnt_qposadr[j] for j in jid])
    self.vadr = np.array([m.jnt_dofadr[j] for j in jid])
    # actuator for each policy joint
    act_of_joint = {m.actuator_trnid[a, 0]: a for a in range(m.nu)}
    self.act = np.array([act_of_joint[j] for j in jid])
    self.pelvis = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, prefix + "pelvis")
    self.torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, prefix + "torso_link")
    fj = m.body_jntadr[self.pelvis]
    assert m.jnt_type[fj] == mujoco.mjtJoint.mjJNT_FREE
    self.root_q = m.jnt_qposadr[fj]
    self.root_v = m.jnt_dofadr[fj]

    def sens(name):
      i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, prefix + name)
      assert i >= 0, name
      return slice(m.sensor_adr[i], m.sensor_adr[i] + m.sensor_dim[i])

    self.s_linvel = sens("imu_lin_vel")
    self.s_angvel = sens("imu_ang_vel")
    # sanity: model PD gains equal the policy's training gains
    kp = m.actuator_gainprm[self.act, 0]
    kd = -m.actuator_biasprm[self.act, 2]
    assert np.allclose(kp, meta.kp, atol=2e-3), np.abs(kp - meta.kp).max()
    assert np.allclose(kd, meta.kd, atol=2e-3), np.abs(kd - meta.kd).max()
    self.meta = meta

  def projected_gravity(self, d: mujoco.MjData) -> np.ndarray:
    q = d.qpos[self.root_q + 3:self.root_q + 7]
    out = np.zeros(3)
    qi = np.array([q[0], -q[1], -q[2], -q[3]])
    mujoco.mju_rotVecQuat(out, np.array([0.0, 0.0, -1.0]), qi)
    return out

  def observe(self, d: mujoco.MjData, last_action: np.ndarray, command: np.ndarray,
              episode_t: float = 0.0, hand_cmd: np.ndarray | None = None,
              person_rel: np.ndarray | None = None) -> np.ndarray:
    """Actor observation in the policy's term order.

    episode_t: time since the policy's episode start (drives the open-loop gait clock 'phase').
    hand_cmd:  [xL,yL,zL,xR,yR,zR] hand targets in the pelvis frame (hand-command policies only).
    """
    parts = []
    for n in self.meta.obs_names:
      if n == "base_lin_vel":
        parts.append(d.sensordata[self.s_linvel])
      elif n == "base_ang_vel":
        parts.append(d.sensordata[self.s_angvel])
      elif n == "projected_gravity":
        parts.append(self.projected_gravity(d))
      elif n == "joint_pos":
        parts.append(d.qpos[self.qadr] - self.meta.default_pos)
      elif n == "joint_vel":
        parts.append(d.qvel[self.vadr])
      elif n == "actions":
        parts.append(last_action)
      elif n == "command":
        parts.append(command)
      elif n == "phase":
        if np.linalg.norm(command) < 0.1:
          parts.append(np.zeros(2))
        else:
          ph = (episode_t % GAIT_PERIOD) / GAIT_PERIOD
          parts.append(np.array([np.sin(2 * np.pi * ph), np.cos(2 * np.pi * ph)]))
      elif n == "hand_pose_cmd_left":
        parts.append(np.asarray(hand_cmd[:3]))
      elif n == "hand_pose_cmd_right":
        parts.append(np.asarray(hand_cmd[3:]))
      elif n == "person_rel":
        parts.append(np.zeros(3) if person_rel is None else np.asarray(person_rel))
    return np.concatenate(parts)

  def targets(self, action: np.ndarray) -> np.ndarray:
    return self.meta.default_pos + self.meta.action_scale * action

  def write_targets(self, d: mujoco.MjData, q_target: np.ndarray) -> None:
    d.ctrl[self.act] = q_target

  def set_default_pose(self, d: mujoco.MjData, height: float = 0.76) -> None:
    d.qpos[self.root_q:self.root_q + 3] = [0, 0, height]
    d.qpos[self.root_q + 3:self.root_q + 7] = [1, 0, 0, 0]
    d.qpos[self.qadr] = self.meta.default_pos
    d.qvel[:] = 0
    d.ctrl[self.act] = self.meta.default_pos
