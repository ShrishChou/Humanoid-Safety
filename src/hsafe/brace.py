"""Debug hand-support controller and wall fixture (milestone 3, session 3: 'verify palm loading').

This is a scripted fixture for checking that the G1 *can* take load through a palm and that support
changes the outcome; it is not the learned recovery controller (milestone 4).
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")


@dataclass
class Wall:
  """Fixed vertical wall parallel to the x axis; its robot-facing face is at y = face_y."""
  face_y: float
  side: int = +1             # +1 wall on the robot's left (+y), -1 on its right
  length: float = 4.0
  height: float = 2.0
  mu: float = 0.8
  name: str = "wall"

  def add_to(self, spec: mujoco.MjSpec) -> None:
    g = spec.worldbody.add_geom()
    g.name = self.name
    g.type = mujoco.mjtGeom.mjGEOM_BOX
    g.size = [self.length / 2, 0.05, self.height / 2]
    g.pos = [0.0, self.face_y + self.side * 0.05, self.height / 2]
    g.friction = [self.mu, 0.005, 0.0001]
    g.rgba = [0.75, 0.72, 0.65, 1.0]


class DebugBrace:
  """Freeze legs/waist at the interrupt pose; drive one palm to the wall at shoulder height.

  Each tick: target = shoulder projected onto the wall plane, pushed `press` m into the wall so the
  soft PD (kp ~14 N m/rad) produces a preload; damped-least-squares IK over the arm joints on a scratch
  copy of the state gives the commanded arm posture.
  """

  def __init__(self, sim, wall: Wall, hand: str = "left", press: float = 0.05,
               iters: int = 15, lam: float = 0.05, legs: str = "walker", arm: str = "posture",
               ramp: float = 0.15):
    """legs: 'walker' = walker keeps running every non-arm joint (arm targets overridden);
    'hold' = freeze every non-arm joint at the last *commanded* targets. (Holding measured joint
    positions collapses the robot: the walker's targets carry the gravity-compensation offset.)"""
    m = sim.m
    self.legs, self.arm, self.ramp = legs, arm, ramp
    self.t_start = None
    self.q_arm0 = None
    # straight arm abducted to horizontal toward the wall (shoulder pitch, roll, yaw, elbow, wrist roll)
    roll = 1.45 if hand == "left" else -1.45
    self.q_posture = np.array([0.0, roll, 0.0, 0.0, 0.0])
    self.sim, self.wall, self.press, self.iters, self.lam = sim, wall, press, iters, lam
    self.geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"robot/{hand}_hand_collision")
    self.body = m.geom_bodyid[self.geom]
    self.shoulder = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"robot/{hand}_shoulder_pitch_link")
    names = sim.walker.meta.joint_names
    self.pidx = np.array([names.index(f"{hand}_{j}_joint") for j in ARM])   # policy-order indices
    self.dofs = sim.io.vadr[self.pidx]
    self.qadr = sim.io.qadr[self.pidx]
    self.scratch = mujoco.MjData(m)
    self.wall_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, wall.name)
    self.hold = None

  def __call__(self, sim) -> np.ndarray:
    m, d = sim.m, sim.d
    if self.legs == "walker":
      obs = sim.io.observe(d, sim.last_action, sim.exec.twist, d.time, sim.exec.hands)
      a = sim.walker(obs)
      sim.last_action = a
      base = sim.io.targets(a)
    else:
      if self.hold is None:
        self.hold = sim.io.targets(sim.last_action)
      base = self.hold
    if self.arm == "posture":
      if self.t_start is None:
        self.t_start, self.q_arm0 = d.time, base[self.pidx].copy()
      a = min(1.0, (d.time - self.t_start) / self.ramp)
      out = base.copy()
      out[self.pidx] = (1 - a) * self.q_arm0 + a * self.q_posture
      return out
    tgt = d.xpos[self.shoulder].copy()
    tgt[1] = self.wall.face_y + self.wall.side * self.press
    s = self.scratch
    s.qpos[:] = d.qpos
    jac = np.zeros((3, m.nv))
    for _ in range(self.iters):
      mujoco.mj_kinematics(m, s)
      mujoco.mj_comPos(m, s)
      p = s.geom_xpos[self.geom]
      e = np.clip(tgt - p, -0.1, 0.1)
      mujoco.mj_jac(m, s, jac, None, p, self.body)
      J = jac[:, self.dofs]
      dq = J.T @ np.linalg.solve(J @ J.T + self.lam ** 2 * np.eye(3), e)
      q = s.qpos[self.qadr] + dq
      lo = m.jnt_range[[m.dof_jntid[v] for v in self.dofs], 0]
      hi = m.jnt_range[[m.dof_jntid[v] for v in self.dofs], 1]
      s.qpos[self.qadr] = np.clip(q, lo, hi)
    out = base.copy()
    out[self.pidx] = s.qpos[self.qadr]
    return out

  def palm_force(self) -> float:
    """Normal force between the bracing hand and the wall, N."""
    m, d = self.sim.m, self.sim.d
    f6 = np.zeros(6)
    tot = 0.0
    for i in range(d.ncon):
      c = d.contact[i]
      if {c.geom1, c.geom2} == {self.geom, self.wall_geom}:
        mujoco.mj_contactForce(m, d, i, f6)
        tot += abs(f6[0])
    return tot

  def robot_wall_contacts(self) -> list[str]:
    m, d = self.sim.m, self.sim.d
    out = set()
    for i in range(d.ncon):
      c = d.contact[i]
      if self.wall_geom in (c.geom1, c.geom2):
        g = c.geom2 if c.geom1 == self.wall_geom else c.geom1
        out.add((mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or "?").split("/")[-1])
    return sorted(out)
