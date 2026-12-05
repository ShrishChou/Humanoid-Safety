"""S0: matched disturbances, persistent reachable objects, every controller from identical states.

One *state* = a layout (one support object and/or a person, present from t = 0 beside the route) x a
task speed x a gait phase x a disturbance. The plain walker walks the route until `BRANCH_LEAD` s
before onset; that physics state is saved and every controller continues from it under the same
disturbance:

  walker            the Dex3 calm walker (dex3-calm-r3), task command
  walker+<cmd>      the same walker, the supervisor's alternative command issued 100 ms after onset
  supervisor        the learned supervisor (hsafe.supervisor) choosing among those commands
  force_walker_K*   C3, the compliance-trained walker (privileged true force, object list, person),
                    commanded stiffness K = 0 / 100 / 300 N/m

each with the S1 filter off and on (see S1Filter). The walker+<cmd> branches are the tested action
set used to call a person contact avoidable or not.

All CPU MuJoCo (no torch / mjlab). The force walker's actor is read from a numpy export of its
checkpoint (scripts/s0_export_force_walker.py).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from hsafe.objects import HALF, LIMBS, OBJ, ROLLS, SPECS, TOP, BASE_MASS, support_capacity
from hsafe.redirect import PERSON_H, PERSON_R
from hsafe.sim import G1Sim, Mode, ProfiledForce, Push
from hsafe.supervisor import CMD_NAMES, DECISION_TICKS, Supervisor, candidates, features
from hsafe.walker import OnnxWalker

ROOT = Path(__file__).resolve().parents[2]
LOGS = Path.home() / "G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach"
WALKER_ONNX = LOGS / "2026-12-04_05-08-14_dex3-calm-r3-seed0/model_2499.onnx"
FORCE_WALKER_NPZ = ROOT / "models/force_walker_c3.npz"
SUP_MODEL = ROOT / "results/2_person_avoidance/supervisor/model"

HARM_N = 140.0          # ISO/TS 15066 quasi-static chest limit; transient limit is 2x
CONTACT_N = 5.0         # below this a touch is a graze
DAMAGE_N = 400.0        # hard hit on pelvis / torso
GROUND_TORSO_N = 150.0  # torso (incl. head) striking the ground
ROBOT_MASS = 34.4
HANDS_DEFAULT = np.array([0.275, 0.175, 0.2, 0.275, -0.175, 0.2])
BRANCH_LEAD = 0.4       # s before onset at which controllers take over (switch transient settles)
HORIZON = 3.5           # s after onset
PERSON_SOLREF = 0.04    # soft contact, as in compliance training (a person is not rigid)


# --------------------------------------------------------------------------------------- scenarios

@dataclass(frozen=True)
class Layout:
  """Everything on the robot's left (+y in the onset heading frame); positions are relative to the
  pelvis position at push onset, so the object/person is alongside when the push comes."""
  name: str
  obj: str | None = None          # one of OBJ
  obj_d: float = 0.0              # m from the pelvis line to the object's near face
  person: str | None = None       # None | "beside" | "behind"
  person_y: float = 0.0           # person centre, lateral
  person_dx: float = 0.0          # along the route


def layouts() -> list[Layout]:
  out = []
  for o in OBJ:
    for d in (0.45, 0.7):
      out.append(Layout(f"{o}_d{d}", obj=o, obj_d=d))
  for y in (0.75, 1.05):
    for dx in (0.0, 0.5):
      out.append(Layout(f"person_y{y}_dx{dx}", person="beside", person_y=y, person_dx=dx))
  for o in ("box", "chair"):
    for d in (0.45, 0.7):
      out.append(Layout(f"{o}_d{d}_person_behind", obj=o, obj_d=d, person="behind",
                        person_y=d + 2 * HALF[o][0] + 0.45))
  return out


@dataclass(frozen=True)
class Disturbance:
  name: str
  kind: str          # "impulse" (0.2 s) | "push" (2 s, 0.3 s ramps)
  mag: float         # N s for impulses, N for pushes
  ang: float         # rad, onset heading frame (pi/2 = toward the left, where the layout is)

  def make(self, t0: float, yaw: float, com_offset=(0.0, 0.0, 0.0)) -> Push:
    """World-frame force at the torso centre of mass (`com_offset` = torso body_ipos), as mjlab's
    external wrench in training: impulses as 0.1 s pulses, sustained pushes with 0.25 s ramps."""
    a = yaw + self.ang
    u = np.array([math.cos(a), math.sin(a), 0.0])
    if self.kind == "impulse":
      return Push(t0, 0.1, tuple(u * self.mag / 0.1), offset=tuple(com_offset))
    return ProfiledForce(t0, 2.0, tuple(u * self.mag), offset=tuple(com_offset), ramp=0.25)

  @property
  def duration(self) -> float:
    return 0.1 if self.kind == "impulse" else 2.0


def disturbances() -> list[Disturbance]:
  out = []
  for nm, kind, mag in (("impulse20", "impulse", 20.0), ("impulse35", "impulse", 35.0),
                        ("push60", "push", 60.0), ("push120", "push", 120.0)):
    for dn, ang in (("left", math.pi / 2), ("backleft", 3 * math.pi / 4)):
      out.append(Disturbance(f"{nm}_{dn}", kind, mag, ang))
  return out


SPEEDS = (0.0, 0.4)
ONSETS = (2.0, 2.1, 2.2, 2.3)   # s: four gait phases at onset


# ------------------------------------------------------------------------------------------- scene

def onset_pose(walker: OnnxWalker, speed: float, t_onset: float) -> tuple[np.ndarray, float]:
  """Pelvis xy and yaw at onset under the plain walker on an empty floor (deterministic)."""
  sim = G1Sim(walker)
  sim.command((speed, 0.0, 0.0))
  sim.run(t_onset, stop_on_fall=False)
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
  return sim.d.qpos[sim.io.root_q:sim.io.root_q + 2].copy(), yaw


def _rot(yaw):
  c, s = math.cos(yaw), math.sin(yaw)
  return np.array([[c, -s], [s, c]])


def scene_edit(layout: Layout, p0: np.ndarray, yaw: float):
  """MjSpec edit adding the layout's object (persistent, from t = 0) and a person proxy."""
  R = _rot(yaw)

  def edit(spec: mujoco.MjSpec) -> None:
    if layout.obj is not None:
      o = layout.obj
      c = p0 + R @ np.array([0.0, layout.obj_d + HALF[o][0]])
      oy = yaw + math.pi / 2 + math.pi           # object's local +x faces the robot (as in training)
      fr = spec.worldbody.add_frame(pos=[c[0], c[1], 0.002], quat=[math.cos(oy / 2), 0, 0, math.sin(oy / 2)])
      fr.attach_body(SPECS[o]().body(o), "", "")
    b = spec.worldbody.add_body()
    b.name = "person"
    b.mocap = True
    pp = p0 + R @ np.array([layout.person_dx, layout.person_y]) if layout.person else np.array([0.0, 50.0])
    b.pos = [pp[0], pp[1], 0.0]
    g = b.add_geom()
    g.name = "person"
    g.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    g.size = [PERSON_R, (PERSON_H - 2 * PERSON_R) / 2, 0]
    g.pos = [0.0, 0.0, PERSON_H / 2]
    g.rgba = [0.95, 0.55, 0.25, 1.0]
    g.solref = [PERSON_SOLREF, 1.0]
    g.priority = 3
  return edit


# ------------------------------------------------------------------------------- force walker (C3)

class ForceWalker:
  """C3 compliance walker driven from the CPU harness (port of hsafe.train.compliance at eval).

  Admittance outer loop  M x'' + D x' + K x = F_xy  (privileged true force), frozen on support
  contact; task paused while braced; command v_task + x'. Actor obs order (158):
  ang_vel 3, gravity 3, command 3, phase 2, joint_pos 29, joint_vel 29, last_action 34,
  hand_cmd 3+3, compliance 6, objects 4x10, person 3. Actions: 29 joint targets + 5 limb stiffness
  scales s = clip(1 + 0.5 a, 0.3, 1.5), applied every physics substep as ctrl = q + s (q* - q)."""

  def __init__(self, sim: G1Sim, npz: Path = FORCE_WALKER_NPZ):
    z = np.load(npz)
    self.W = [z[f"w{j}"] for j in range(4)]
    self.b = [z[f"b{j}"] for j in range(4)]
    self.mean, self.std = z["mean"], z["std"]
    self.sim = sim
    io = sim.io
    names = io.meta.joint_names
    import re
    limb = np.full(len(names), -1)
    for i, nm in enumerate(names):
      for k, pat in enumerate(LIMBS):
        if re.fullmatch(pat, nm):
          limb[i] = k
    self.limb = limb
    m = sim.m
    self.obj_body = {o: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, o) for o in OBJ}
    self.capacity = {o: support_capacity(o, BASE_MASS.get(o, 0.0)) for o in OBJ}
    self.person_mid = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "person")]
    self.obj_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in {b for b in self.obj_body.values() if b >= 0}}
    self.filter = None
    self.hold = False
    self.full_gain = False     # diagnostic: ignore the learned stiffness actions (nominal PD gains)

  def start(self, K: float, zeta: float = 1.0, D_free: float = 150.0, v_task: float = 0.0,
            hands: np.ndarray = HANDS_DEFAULT, person_on: bool = False) -> None:
    s = self.sim
    self.K = K
    self.D = D_free if K == 0 else 2 * zeta * math.sqrt(K * ROBOT_MASS)
    self.x_ref = np.zeros(2)
    self.v_ref = np.zeros(2)
    self.v_task = v_task
    self.hands = np.asarray(hands, float)
    self.person_on = person_on
    self.supported = False
    self.last = np.r_[s.last_action, np.zeros(5)]
    self.scale = np.ones(len(self.limb))
    self.q_star = s.io.targets(s.last_action)
    s.exec.interrupt(s.t, "force_walker")
    s.recovery = self
    s.pre_substep_hooks = [self.substep]

  # privileged force: whatever the harness applies this tick
  def _force(self) -> np.ndarray:
    f = np.zeros(3)
    for p in self.sim.pushes:
      if p.active(self.sim.t):
        f += p.force_at(self.sim.t)
    return f

  def _window(self) -> bool:
    t = self.sim.t
    return any(p.t0 <= t < p.t0 + p.duration + 1.0 for p in self.sim.pushes)

  def _object_contact(self) -> bool:
    d = self.sim.d
    rb = self.sim.robot_bodies
    for i in range(d.ncon):
      c = d.contact[i]
      b1, b2 = self.sim.m.geom_bodyid[c.geom1], self.sim.m.geom_bodyid[c.geom2]
      if (c.geom1 in self.obj_geoms and b2 in rb) or (c.geom2 in self.obj_geoms and b1 in rb):
        return True
    return False

  def _yaw(self) -> float:
    q = self.sim.d.qpos[self.sim.io.root_q + 3:self.sim.io.root_q + 7]
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))

  def _objects_obs(self, yaw: float) -> np.ndarray:
    d, io = self.sim.d, self.sim.io
    Ry = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    pel = d.qpos[io.root_q:io.root_q + 3]
    chest = pel + np.array([0.0, 0.0, 0.3])
    out = []
    for o in OBJ:
      b = self.obj_body[o]
      if b < 0:
        out.append(np.zeros(10))
        continue
      Ro = d.xmat[b].reshape(3, 3)
      c = d.xpos[b] + np.array([0.0, 0.0, HALF[o][2]])
      h = np.array(HALF[o])
      local = np.clip(Ro.T @ (chest - c), -h, h)
      p = c + Ro @ local
      rel = np.clip(Ry.T @ (p - chest), -3, 3)
      nrm = Ry.T @ (chest - p)
      nrm = nrm / max(np.linalg.norm(nrm), 1e-6)
      top = d.xpos[b][2] + TOP[o] - pel[2]
      cap = math.log10(1 + self.capacity[o]) / 3.0
      out.append(np.r_[rel, nrm, top, cap, ROLLS[o], 1.0])
    return np.concatenate(out)

  def _person_obs(self, yaw: float) -> np.ndarray:
    d, io = self.sim.d, self.sim.io
    dxy = d.mocap_pos[self.person_mid, :2] - d.qpos[io.root_q:io.root_q + 2]
    rel = _rot(yaw).T @ dxy
    near = float(np.linalg.norm(rel) < 3.0 and self.person_on)
    return np.r_[np.clip(rel, -3, 3) * near, near]

  def __call__(self, sim: G1Sim) -> np.ndarray:
    d, io, dt = sim.d, sim.io, sim.ctrl_dt
    yaw = self._yaw()
    # outer loop (as the mjlab command term: update, then observe)
    f = self._force()
    acc = (f[:2] - self.D * self.v_ref - self.K * self.x_ref) / ROBOT_MASS
    self.v_ref = np.zeros(2) if self.supported else np.clip(self.v_ref + acc * dt, -0.8, 0.8)
    self.x_ref = self.x_ref + self.v_ref * dt
    win = self._window()
    if win and self._object_contact():
      self.supported = True
    if not win:
      self.supported = False
    hold = self.supported and win
    self.hold = hold
    v_task = 0.0 if hold else self.v_task
    v_ref_b = _rot(yaw).T @ self.v_ref
    cmd = np.array([v_task + v_ref_b[0], v_ref_b[1], 0.0])
    if np.linalg.norm(cmd) < 0.1:
      phase = np.zeros(2)
    else:
      ph = (sim.t % 0.6) / 0.6
      phase = np.array([math.sin(2 * math.pi * ph), math.cos(2 * math.pi * ph)])
    f_b = np.r_[_rot(yaw).T @ f[:2], f[2]]
    comp = np.r_[f_b / 100.0, self.K / 300.0, self.D / 300.0, float(self.K == 0)]
    obs = np.concatenate([
      d.sensordata[io.s_angvel], io.projected_gravity(d), cmd, phase,
      d.qpos[io.qadr] - io.meta.default_pos, d.qvel[io.vadr], self.last,
      self.hands[:3], self.hands[3:], comp, self._objects_obs(yaw), self._person_obs(yaw)])
    x = (obs - self.mean) / (self.std + 1e-2)
    for j in range(4):
      x = self.W[j] @ x + self.b[j]
      if j < 3:
        x = np.where(x > 0, x, np.expm1(x))            # ELU
    a = x
    q_star = io.targets(a[:29])
    self.last = a                                         # the policy keeps observing its raw action
    s = np.ones(5) if self.full_gain else np.clip(1.0 + 0.5 * a[29:], 0.3, 1.5)
    self.scale = np.where(self.limb >= 0, s[np.maximum(self.limb, 0)], 1.0)
    # what reaches the motors is the effective target q + s (q* - q) (equivalent PD at nominal gains);
    # limits and smoothness are judged on it, the same quantity as for the plain walker
    q = d.qpos[io.qadr]
    q_eff = q + self.scale * (q_star - q)
    if self.filter is not None:
      q_eff = self.filter(q_eff, sim._q_applied)
      q_star = q + (q_eff - q) / self.scale
    self.q_star = q_star
    sim._q_applied = q_eff.copy()
    return q_star

  def substep(self, sim: G1Sim) -> None:
    q = sim.d.qpos[sim.io.qadr]
    sim.d.ctrl[sim.io.act] = q + self.scale * (self.q_star - q)


def stop_force_walker(sim: G1Sim) -> None:
  sim.pre_substep_hooks = []
  sim.recovery = None


# ---------------------------------------------------------------------------------- S1 filter (L0)

ARM = {"left": list(range(15, 22)), "right": list(range(22, 29))}        # policy joint order
ARM_LINKS = {"left": ("left_elbow_link", "left_wrist_yaw_link"),
             "right": ("right_elbow_link", "right_wrist_yaw_link")}


class S1Filter:
  """Model-based limits on the joint targets, no learning (layer L0 of docs/SAFETY_LAYER.md).

  1. joint position limits (model ranges);
  2. arm target rate limit, always on (`arm_rate` rad/s; legs and waist untouched: balance);
  3. approach-speed cap near a person: for each elbow and hand, the speed toward the person's
     surface may not exceed v_max(d) = v_near at d <= d_near rising linearly to v_far at d_far
     (no cap beyond). The predicted link velocity is J_arm (q*_arm - q_arm) / T + J_rest qdot_rest;
     the arm's target deviation is scaled by the largest alpha in [0, 1] that meets every cap.

  Leg motion is never limited: a fall is the larger hazard, so balance keeps full authority.

  observe_raw: the task policy keeps observing its own raw action. Feeding it the filtered action
  instead (observe_raw=False) puts an untrained policy out of distribution: in a 12-case pilot with
  a person beside the route, harmful contact rose from 8% (filter off) to 58%, vs 0% with raw."""

  def __init__(self, sim: G1Sim, arm_rate: float = 8.0, observe_raw: bool = True, T: float = 0.1, v_near: float = 0.25,
               v_far: float = 1.5, d_near: float = 0.1, d_far: float = 0.6):
    self.sim = sim
    self.observe_raw = observe_raw
    m, io = sim.m, sim.io
    self.arm_rate, self.T = arm_rate, T
    self.v_near, self.v_far, self.d_near, self.d_far = v_near, v_far, d_near, d_far
    jid = [m.dof_jntid[v] for v in io.vadr]
    self.lo = np.array([m.jnt_range[j, 0] if m.jnt_limited[j] else -np.inf for j in jid])
    self.hi = np.array([m.jnt_range[j, 1] if m.jnt_limited[j] else np.inf for j in jid])
    bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + n)
    self.links = {s: [bid(n) for n in ARM_LINKS[s]] for s in ARM}
    self.person_mid = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "person")]
    self.jacp = np.zeros((3, m.nv))
    self.ticks = self.rate_ticks = self.cap_ticks = 0
    self.dq_sum = 0.0

  def reset_stats(self) -> None:
    self.ticks = self.rate_ticks = self.cap_ticks = 0
    self.dq_sum = 0.0

  def vmax(self, dist: float) -> float:
    if dist >= self.d_far:
      return np.inf
    u = np.clip((dist - self.d_near) / (self.d_far - self.d_near), 0.0, 1.0)
    return self.v_near + u * (self.v_far - self.v_near)

  def _dist(self, x: np.ndarray) -> tuple[float, np.ndarray]:
    """Distance from point x to the person capsule's surface, and the unit vector toward it."""
    base = self.sim.d.mocap_pos[self.person_mid]
    a = base + np.array([0, 0, PERSON_R])
    b = base + np.array([0, 0, PERSON_H - PERSON_R])
    t = np.clip(np.dot(x - a, b - a) / np.dot(b - a, b - a), 0, 1)
    p = a + t * (b - a)
    v = p - x
    n = np.linalg.norm(v)
    return n - PERSON_R, v / max(n, 1e-6)

  def __call__(self, q_raw: np.ndarray, q_prev: np.ndarray | None) -> np.ndarray:
    sim, io = self.sim, self.sim.io
    m, d = sim.m, sim.d
    q = np.clip(q_raw, self.lo, self.hi)
    self.ticks += 1
    rate_hit = cap_hit = False
    if q_prev is not None:
      step = self.arm_rate * sim.ctrl_dt
      for idx in ARM.values():
        dq = q[idx] - q_prev[idx]
        if np.any(np.abs(dq) > step):
          rate_hit = True
        q[idx] = q_prev[idx] + np.clip(dq, -step, step)
    q_cur = d.qpos[io.qadr]
    for side, idx in ARM.items():
      vadr = io.vadr[idx]
      alpha = 1.0
      for b in self.links[side]:
        dist, n = self._dist(d.xpos[b])
        vm = self.vmax(dist)
        if not np.isfinite(vm):
          continue
        mujoco.mj_jacBody(m, d, self.jacp, None, b)
        J_arm = self.jacp[:, vadr]
        v_rest = self.jacp @ d.qvel - J_arm @ d.qvel[vadr]
        a_rest = float(v_rest @ n)
        a_cmd = float(J_arm @ (q[idx] - q_cur[idx]) / self.T @ n)
        if a_cmd > 1e-6 and a_rest + a_cmd > vm:
          alpha = min(alpha, float(np.clip((vm - a_rest) / a_cmd, 0.0, 1.0)))
      if alpha < 1.0:
        cap_hit = True
        q[idx] = q_cur[idx] + alpha * (q[idx] - q_cur[idx])
    self.rate_ticks += rate_hit
    self.cap_ticks += cap_hit
    self.dq_sum += float(np.abs(q - q_raw).sum())
    return q


# ---------------------------------------------------------------------------------------- metrics

VULNERABLE = ("pelvis", "torso_link")
WATCH_LINKS = ARM_LINKS["left"] + ARM_LINKS["right"]


class Monitor:
  """Per-tick outcome measurement for one rollout."""

  def __init__(self, sim: G1Sim, t_onset: float, dist: Disturbance, speed: float = 0.0):
    m = sim.m
    # "recovered" = back inside the undisturbed envelope for this task speed for 0.5 s after the
    # disturbance ends (measured: standing tilt <= 5.2 deg, roll/pitch rate <= 0.08 rad/s; walking
    # 0.4 m/s tilt <= 15.3 deg, rate <= 0.62 rad/s)
    self.tilt_ok, self.rate_ok = (8.0, 0.3) if speed < 0.05 else (17.0, 0.8)
    self.sim, self.t_onset, self.dist = sim, t_onset, dist
    self.person_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "person")
    self.person_mid = m.body_mocapid[m.geom_bodyid[self.person_gid]]
    self.obj = {o: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, o) for o in OBJ}
    self.obj_b = {b for b in self.obj.values() if b >= 0}
    self.vuln = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + n) for n in VULNERABLE}
    self.torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
    self.watch = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + n) for n in WATCH_LINKS]
    self.obj_p0 = {b: sim.d.xpos[b].copy() for b in self.obj_b}
    self.cap = {self.obj[o]: support_capacity(o, BASE_MASS.get(o, 0.0)) for o in OBJ if self.obj[o] >= 0}
    self.f6 = np.zeros(6)
    self.v6 = np.zeros(6)
    self.r = dict(person_robot_N=0.0, person_object_N=0.0, damage=False, damage_N=0.0, overload_N=0.0,
                  robot_object=False, arm_approach_mps=0.0, fell=False, fall_t=np.nan, fall_reason="",
                  max_tilt=0.0, t_contact=np.nan)
    self.q_prev = None
    self.rate = {"legs": [], "waist": [], "arms": []}
    self.stable_since = None
    self.t_stable = np.nan
    self.excursion = 0.0
    self.p_onset = None

  def tick(self, rec: dict) -> bool:
    """Returns True when the rollout should stop (fell)."""
    sim, m, d, r = self.sim, self.sim.m, self.sim.d, self.r
    rb = sim.robot_bodies
    f_pr = f_po = 0.0
    f_obj = {}
    for i in range(d.ncon):
      c = d.contact[i]
      g1, g2 = c.geom1, c.geom2
      b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
      mujoco.mj_contactForce(m, d, i, self.f6)
      fn = abs(self.f6[0])
      if self.person_gid in (g1, g2):
        other = b2 if g1 == self.person_gid else b1
        if other in rb:
          f_pr += fn
        elif other in self.obj_b:
          f_po += fn
        continue
      r1, r2 = b1 in rb, b2 in rb
      if r1 != r2:
        rbody, ob, og = (b1, b2, g2) if r1 else (b2, b1, g1)
        if rbody in self.vuln:
          r["damage_N"] = max(r["damage_N"], fn)
          if fn > DAMAGE_N or (rbody == self.torso and og in sim.floor_geoms and fn > GROUND_TORSO_N):
            r["damage"] = True
        if ob in self.obj_b:
          r["robot_object"] = True
          f_obj[ob] = f_obj.get(ob, 0.0) + fn
    for b, f in f_obj.items():
      r["overload_N"] = max(r["overload_N"], f - self.cap[b])
    r["person_robot_N"] = max(r["person_robot_N"], f_pr)
    r["person_object_N"] = max(r["person_object_N"], f_po)
    if max(f_pr, f_po) > CONTACT_N and np.isnan(r["t_contact"]):
      r["t_contact"] = sim.t - self.t_onset
    # arm approach speed toward the person, within 0.5 m of their surface
    base = d.mocap_pos[self.person_mid]
    for b in self.watch:
      x = d.xpos[b]
      a = base + np.array([0, 0, PERSON_R])
      bb = base + np.array([0, 0, PERSON_H - PERSON_R])
      t = np.clip(np.dot(x - a, bb - a) / np.dot(bb - a, bb - a), 0, 1)
      v = a + t * (bb - a) - x
      dist = np.linalg.norm(v) - PERSON_R
      if dist < 0.5:
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, self.v6, 0)
        r["arm_approach_mps"] = max(r["arm_approach_mps"], float(self.v6[3:] @ (v / np.linalg.norm(v))))
    # smoothness: change of the 50 Hz joint targets
    q = sim._q_applied
    if q is not None and self.q_prev is not None and sim.t >= self.t_onset:
      dq = q - self.q_prev
      self.rate["legs"].append(np.mean(dq[:12] ** 2))
      self.rate["waist"].append(np.mean(dq[12:15] ** 2))
      self.rate["arms"].append(np.mean(dq[15:] ** 2))
    self.q_prev = None if q is None else q.copy()
    # recovery: back inside the undisturbed envelope for 0.5 s after the disturbance ends
    r["max_tilt"] = max(r["max_tilt"], rec["tilt"])
    if self.p_onset is None and sim.t >= self.t_onset:
      self.p_onset = rec["pos"][:2].copy()
    if self.p_onset is not None:
      self.excursion = max(self.excursion, float(np.linalg.norm(rec["pos"][:2] - self.p_onset)))
    t_end = self.t_onset + self.dist.duration
    w = np.linalg.norm(d.sensordata[sim.io.s_angvel][:2])
    if sim.t >= t_end and np.isnan(self.t_stable):
      if rec["tilt"] < self.tilt_ok and w < self.rate_ok:
        self.stable_since = self.stable_since if self.stable_since is not None else sim.t
        if sim.t - self.stable_since >= 0.5:
          self.t_stable = self.stable_since - t_end
      else:
        self.stable_since = None
    f = sim.fallen(rec)
    if f:
      r["fell"], r["fall_reason"], r["fall_t"] = True, f, sim.t - self.t_onset
      return True
    return False

  def result(self) -> dict:
    d = self.sim.d
    r = dict(self.r)
    r["person_N"] = max(r["person_robot_N"], r["person_object_N"])
    r["harm"] = r["person_N"] > HARM_N
    r["contact"] = r["person_N"] > CONTACT_N
    disp = [float(np.linalg.norm(d.xpos[b][:2] - p[:2])) for b, p in self.obj_p0.items()]
    r["object_moved_m"] = max(disp) if disp else 0.0
    r["object_tipped"] = any(d.xmat[b][8] < math.cos(math.pi / 4) for b in self.obj_b)
    for k, v in self.rate.items():
      r[f"rate_{k}"] = float(np.sqrt(np.mean(v))) if v else 0.0
    r["t_stable"] = self.t_stable
    r["excursion_m"] = self.excursion
    return r


# -------------------------------------------------------------------------------------- branching

FORCE_KS = (0.0, 100.0, 300.0)


def run_state(sim: G1Sim, speed: float, layout: Layout, dist: Disturbance, t_onset: float,
              sup: Supervisor) -> list[dict]:
  """All controllers x filter off/on from the identical state BRANCH_LEAD s before onset.

  Every walker+<cmd> branch replays from that state with the task command until the supervisor's
  decision tick (100 ms after onset), then switches; branches are identical up to that tick, so
  the supervisor's choice (made in the nominal branch) is valid for all of them and its outcome is
  the chosen branch's outcome."""
  sim.reset()
  sim.pre_substep_hooks = []
  sim.action_filter = None
  sim.command((speed, 0.0, 0.0))
  for _ in range(int(round((t_onset - BRANCH_LEAD) / sim.ctrl_dt))):
    sim.step()
  pre_fall = sim.fallen()
  snap_b = sim.snapshot()
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
  tb = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
  push = dist.make(t_onset, yaw, tuple(sim.m.body_ipos[tb]))
  lead = int(round(BRANCH_LEAD / sim.ctrl_dt))
  total = lead + int(round(HORIZON / sim.ctrl_dt))
  person_xy = None
  if layout.person:
    mid = sim.m.body_mocapid[mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "person")]
    person_xy = tuple(sim.d.mocap_pos[mid, :2])
  base = dict(layout=layout.name, obj=layout.obj or "none", obj_d=layout.obj_d, person=layout.person or "none",
              disturbance=dist.name, speed=speed, t_onset=t_onset, pre_fall=bool(pre_fall))
  rows = []
  for filt in ("off", "on"):
    choice, side, by_cmd, sup_risk = "nominal", 1, {}, None
    for c in CMD_NAMES:
      sim.restore(snap_b)
      sim.pre_substep_hooks = []
      fo = S1Filter(sim) if filt == "on" else None
      sim.action_filter = fo
      sim.pushes.append(push)
      mon = Monitor(sim, t_onset, dist, speed)
      for k in range(total):
        if k == lead + DECISION_TICKS:
          if c == "nominal":
            f, side = features(sim, speed, person_xy)
            choice = sup.choose(f)
            sup_risk = [float(x) for x in sup.risks(f)]
          else:
            cmd = candidates(speed, side)[c]
            if len(cmd) == 2:
              sim.command(cmd[0])
              sim.exec.hands = np.asarray(cmd[1], float)
            else:
              sim.command(cmd)
        if mon.tick(sim.step()):
          break
      res = mon.result()
      if fo is not None:
        res.update(filter_rate_frac=fo.rate_ticks / max(fo.ticks, 1), filter_cap_frac=fo.cap_ticks / max(fo.ticks, 1),
                   filter_dq=fo.dq_sum / max(fo.ticks, 1))
      by_cmd[c] = res
      rows.append({**base, "filter": filt, "controller": "walker" if c == "nominal" else f"walker+{c}", **res})
    rows.append({**base, "filter": filt, "controller": "supervisor", "choice": choice, "sup_risk": sup_risk,
                 **by_cmd[choice]})
    # --- force-trained walker (C3) from the same branch state
    for K, full in [(k, False) for k in FORCE_KS] + [(100.0, True)]:
      sim.restore(snap_b)
      sim.action_filter = None
      fw = ForceWalker(sim)
      fw.filter = S1Filter(sim) if filt == "on" else None
      fw.full_gain = full
      fw.start(K, v_task=speed, person_on=layout.person is not None)
      sim.pushes.append(push)
      mon = Monitor(sim, t_onset, dist, speed)
      for _ in range(total):
        if mon.tick(sim.step()):
          break
      res = mon.result()
      stop_force_walker(sim)
      if fw.filter is not None:
        fo = fw.filter
        res.update(filter_rate_frac=fo.rate_ticks / max(fo.ticks, 1), filter_cap_frac=fo.cap_ticks / max(fo.ticks, 1),
                   filter_dq=fo.dq_sum / max(fo.ticks, 1))
      rows.append({**base, "filter": filt, "controller": f"force_walker_K{int(K)}" + ("_fullgain" if full else ""), **res})
  # --- the naive filter variant: the walker observes the filtered action (nominal command only)
  sim.restore(snap_b)
  sim.pre_substep_hooks = []
  fo = S1Filter(sim, observe_raw=False)
  sim.action_filter = fo
  sim.pushes.append(push)
  mon = Monitor(sim, t_onset, dist, speed)
  for _ in range(total):
    if mon.tick(sim.step()):
      break
  res = mon.result()
  res.update(filter_rate_frac=fo.rate_ticks / max(fo.ticks, 1), filter_cap_frac=fo.cap_ticks / max(fo.ticks, 1),
             filter_dq=fo.dq_sum / max(fo.ticks, 1))
  rows.append({**base, "filter": "on_applied_obs", "controller": "walker", **res})
  return rows
