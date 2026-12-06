"""Adapters that run frozen external G1 controllers inside the CPU MuJoCo harness (hsafe.sim.G1Sim).

Each adapter is a RECOVERY-mode controller (callable: sim -> joint targets in the harness's policy
joint order) that:
  - translates units and joint order by joint *name*;
  - writes its own PD gains, effort limits and armature into the model's actuators (`apply_gains`),
    so the targets *and* gains actually applied are the controller's, and records them;
  - keeps its own observation history and clock.
The physical model is the harness's (G1 + Dex3, MuJoCo); a controller trained on another model or
engine runs under a labelled embodiment/configuration shift (see `Admission.shift`).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np


@dataclass
class Gains:
  """Per-joint actuator settings, keyed by joint name."""
  kp: dict
  kd: dict
  effort: dict
  armature: dict = field(default_factory=dict)


def apply_gains(sim, g: Gains) -> dict:
  """Write position-actuator gains / force limits / armature for each named joint; return what was set."""
  m = sim.m
  applied = {}
  for name in g.kp:
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + name)
    assert j >= 0, name
    acts = [a for a in range(m.nu) if m.actuator_trnid[a, 0] == j]
    assert len(acts) == 1, name
    a = acts[0]
    kp, kd = float(g.kp[name]), float(g.kd[name])
    m.actuator_gainprm[a, 0] = kp
    m.actuator_biasprm[a, 1] = -kp
    m.actuator_biasprm[a, 2] = -kd
    if name in g.effort:
      e = float(g.effort[name])
      m.actuator_forcerange[a] = [-e, e]
      m.actuator_forcelimited[a] = 1
    if name in g.armature:
      m.dof_armature[m.jnt_dofadr[j]] = float(g.armature[name])
    applied[name] = dict(kp=kp, kd=kd, effort=float(m.actuator_forcerange[a, 1]),
                         armature=float(m.dof_armature[m.jnt_dofadr[j]]))
  return applied


def model_gains(sim) -> dict:
  """The harness model's own actuator settings (what a controller runs against by default)."""
  m, out = sim.m, {}
  for a in range(m.nu):
    j = m.actuator_trnid[a, 0]
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j).split("/")[-1]
    out[name] = dict(kp=float(m.actuator_gainprm[a, 0]), kd=float(-m.actuator_biasprm[a, 2]),
                     effort=float(m.actuator_forcerange[a, 1]), armature=float(m.dof_armature[m.jnt_dofadr[j]]))
  return out


def body_frame_ang_vel(sim) -> np.ndarray:
  """Root (pelvis) angular velocity in the pelvis frame: MuJoCo free-joint qvel[3:6] is body-frame."""
  v = sim.io.root_v
  return sim.d.qvel[v + 3:v + 6].copy()
