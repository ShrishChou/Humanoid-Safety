"""CPU MuJoCo experiment harness: one G1, a nominal walker, an interruptible executor, disturbances,
and exact branch save/restore.

Control runs at 50 Hz (dt=0.005, decimation 4), matching mjlab training. The order inside a control
tick mirrors mjlab: observe -> policy -> write targets -> `decimation` physics substeps.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Protocol

import mujoco
import numpy as np

from hsafe.model import ASSET_DIR, build_model, sim_options
from hsafe.walker import OnnxWalker, RobotIO

STATE_SPEC = mujoco.mjtState.mjSTATE_INTEGRATION
FOOT_BODIES = ("left_ankle_roll_link", "right_ankle_roll_link")
HAND_BODIES = ("left_wrist_yaw_link", "right_wrist_yaw_link", "left_rubber_hand", "right_rubber_hand")


# ----------------------------------------------------------------------------------------------
# Disturbances
# ----------------------------------------------------------------------------------------------
@dataclass
class Push:
  """Constant world-frame force on `body` at a body-frame `offset`, for [t0, t0+duration)."""
  t0: float
  duration: float
  force: tuple[float, float, float]
  body: str = "torso_link"
  offset: tuple[float, float, float] = (0.0, 0.0, 0.0)

  @property
  def impulse(self) -> float:
    return float(np.linalg.norm(self.force) * self.duration)

  def active(self, t: float) -> bool:
    return self.t0 <= t < self.t0 + self.duration

  def force_at(self, t: float) -> np.ndarray:
    return np.asarray(self.force, float)


@dataclass
class ProfiledForce(Push):
  """Time-varying world-frame force: `force` scaled by a ramp-hold-ramp profile (ramp seconds each
  side). Sustained loads, slow leans, hand loads."""
  ramp: float = 0.3

  def force_at(self, t: float) -> np.ndarray:
    u = t - self.t0
    s = min(1.0, u / self.ramp, (self.duration - u) / self.ramp) if self.ramp > 0 else 1.0
    return np.asarray(self.force, float) * max(0.0, s)


@dataclass
class FrictionPatch:
  """Flush box on the floor whose friction overrides the foot's (geom priority), for slips."""
  center: tuple[float, float]
  size: tuple[float, float]
  mu: float = 0.08
  name: str = "slip_patch"

  def add_to(self, spec: mujoco.MjSpec) -> None:
    # On its own mocap body so it can be moved per trial via d.mocap_pos: a static world geom moved
    # at runtime keeps the world body's compile-time bounding volume and is never collided.
    b = spec.worldbody.add_body()
    b.name = self.name
    b.mocap = True
    b.pos = [self.center[0], self.center[1], 0.0]
    g = b.add_geom()
    g.name = self.name
    g.type = mujoco.mjtGeom.mjGEOM_BOX
    # Raised 6 mm so a foot on the patch is lifted off the floor plane: a flush patch leaves the
    # plane contact (mu=1) underneath and nothing slips. The mu=1.0 control carries the same step.
    g.size = [self.size[0] / 2, self.size[1] / 2, 0.003]
    g.pos = [0.0, 0.0, 0.003]
    # MuJoCo combines friction with max() at equal priority: without priority a low-mu patch
    # under a high-mu foot changes nothing.
    g.priority = 2
    g.friction = [self.mu, 0.005, 0.0001]
    g.rgba = [0.2, 0.5, 1.0, 0.6]


# ----------------------------------------------------------------------------------------------
# Executor: the single owner of the joint command stream
# ----------------------------------------------------------------------------------------------
class Mode(str, Enum):
  NOMINAL = "nominal"
  RECOVERY = "recovery"


@dataclass
class TaskCommand:
  gen: int                   # generation the sender believed current
  t_apply: float             # sim time at which it should take effect
  twist: tuple[float, float, float]


@dataclass
class Executor:
  mode: Mode = Mode.NOMINAL
  gen: int = 0
  queue: list[TaskCommand] = field(default_factory=list)
  twist: np.ndarray = field(default_factory=lambda: np.zeros(3))
  # hand targets [xL,yL,zL,xR,yR,zR], pelvis frame, for hand-command policies (G1-Force-Movement);
  # default = centre of that policy's training workspace. Ignored by velocity-only walkers.
  hands: np.ndarray = field(default_factory=lambda: np.array([0.275, 0.175, 0.2, 0.275, -0.175, 0.2]))
  rejected: int = 0
  events: list[tuple[float, str]] = field(default_factory=list)

  def submit(self, cmd: TaskCommand) -> bool:
    if cmd.gen != self.gen or self.mode is not Mode.NOMINAL:
      self.rejected += 1
      return False
    self.queue.append(cmd)
    self.queue.sort(key=lambda c: c.t_apply)
    return True

  def interrupt(self, t: float, why: str) -> None:
    self.gen += 1
    self.queue.clear()
    self.mode = Mode.RECOVERY
    self.events.append((t, f"interrupt:{why}"))

  def release(self, t: float) -> None:
    self.gen += 1
    self.queue.clear()
    self.mode = Mode.NOMINAL
    self.twist = np.zeros(3)      # walker restarts from a stand command until the task re-plans
    self.events.append((t, "release"))

  def pop_due(self, t: float) -> None:
    while self.queue and self.queue[0].t_apply <= t + 1e-9:
      c = self.queue.pop(0)
      if c.gen == self.gen:       # late check: a command queued before an interrupt never applies
        self.twist = np.asarray(c.twist, float)
      else:
        self.rejected += 1


class RecoveryController(Protocol):
  def __call__(self, sim: "G1Sim") -> np.ndarray: ...   # returns joint targets, policy order


# ----------------------------------------------------------------------------------------------
# Simulator
# ----------------------------------------------------------------------------------------------
@dataclass
class Snapshot:
  physics: np.ndarray
  last_action: np.ndarray
  executor: Executor
  rng_state: dict
  tick: int
  pushes: list[Push]
  q_applied: np.ndarray | None = None      # action-filter memory (last applied joint targets)


class ActionFilter:
  """Inference-time smoothing of the walker's joint targets (not seen in training).

  ema:   q = alpha * q_raw + (1 - alpha) * q_prev          (alpha 1 = off)
  rate:  |q - q_prev| <= max_rate * dt per joint, rad/s   (None = off)
  """

  def __init__(self, alpha: float = 1.0, max_rate: float | None = None, dt: float = 0.02,
               observe_raw: bool = False):
    self.alpha, self.max_rate, self.dt = alpha, max_rate, dt
    self.observe_raw = observe_raw      # True for walkers trained with this filter in the loop (mjlab: raw)

  def __call__(self, q_raw: np.ndarray, q_prev: np.ndarray | None) -> np.ndarray:
    if q_prev is None:
      return q_raw
    q = self.alpha * q_raw + (1 - self.alpha) * q_prev
    if self.max_rate is not None:
      step = self.max_rate * self.dt
      q = q_prev + np.clip(q - q_prev, -step, step)
    return q


class G1Sim:
  def __init__(self, walker: OnnxWalker | None = None,
               scene_edit: Callable[[mujoco.MjSpec], None] | None = None, seed: int = 0):
    self.walker = walker or OnnxWalker()
    scene_dir = ASSET_DIR / self.walker.scene
    self.m = build_model(scene_edit, scene_dir=scene_dir)
    self.d = mujoco.MjData(self.m)
    self.decimation = sim_options(scene_dir)["decimation"]
    self.ctrl_dt = self.m.opt.timestep * self.decimation
    self.io = RobotIO(self.m, self.walker.meta)
    self.rng = np.random.default_rng(seed)
    self.exec = Executor()
    self.pushes: list[Push] = []
    self.recovery: RecoveryController | None = None
    self.last_action = np.zeros(self.walker.nj)
    self.substep_hooks: list = []      # called after every physics step (e.g. disturbance observers)
    self.pre_substep_hooks: list = []  # called before every physics step (e.g. per-substep stiffness scaling)
    self.action_filter = None          # optional: (q_target_raw, q_applied_prev) -> q_target, see ActionFilter
    if getattr(self.walker, "filter_alpha", None) is not None:   # trained with the filter in the loop
      self.action_filter = ActionFilter(self.walker.filter_alpha, observe_raw=True)
    self._q_applied = None
    self.tick = 0
    self.log: list[dict] = []
    self._ids()
    self.reset()

  # -- setup ---------------------------------------------------------------------------------
  def _ids(self) -> None:
    m = self.m
    bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + n)
    self.foot_ids = [bid(n) for n in FOOT_BODIES]
    self.hand_ids = [i for i in (bid(n) for n in HAND_BODIES) if i >= 0]
    robot_root = self.io.pelvis
    self.robot_bodies = {b for b in range(m.nbody) if self._is_desc(b, robot_root)}
    self.floor_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] not in self.robot_bodies
                        and (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")
                        .startswith(("terrain", "slip_patch"))}
    self.act_frc_lim = m.actuator_forcerange[:, 1].copy()
    self.patch_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "slip_patch")
    self._person_mocap = [m.body_mocapid[b] for b in range(m.nbody) if m.body_mocapid[b] >= 0
                          and (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "").startswith("person")]
    self._uses_person = "person_rel" in self.walker.meta.obs_names

  PERSON_RANGE = 3.5   # m: farther people count as absent (training parks absent people 50 m away)

  def person_rel(self) -> np.ndarray:
    """Nearest person proxy in the pelvis yaw frame (dx, dy, present), as walker A observes it."""
    p = self.d.qpos[self.io.root_q:self.io.root_q + 2]
    q = self.d.qpos[self.io.root_q + 3:self.io.root_q + 7]
    yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    best = None
    for mid in self._person_mocap:
      dxy = self.d.mocap_pos[mid, :2] - p
      if best is None or np.linalg.norm(dxy) < np.linalg.norm(best):
        best = dxy
    if best is None or np.linalg.norm(best) > self.PERSON_RANGE:
      return np.zeros(3)
    c, s_ = np.cos(yaw), np.sin(yaw)
    rel = np.clip([c * best[0] + s_ * best[1], -s_ * best[0] + c * best[1]], -3.0, 3.0)
    return np.array([rel[0], rel[1], 1.0])

  def _is_desc(self, b: int, root: int) -> bool:
    while b > 0:
      if b == root:
        return True
      b = self.m.body_parentid[b]
    return False

  def reset(self, height: float = 0.76) -> None:
    mujoco.mj_resetData(self.m, self.d)
    self.io.set_default_pose(self.d, height)
    mujoco.mj_forward(self.m, self.d)
    self.last_action[:] = 0
    self._q_applied = None
    self.exec = Executor()
    self.pushes = []
    self.tick = 0
    self.log = []

  # -- branch save / restore ---------------------------------------------------------------------
  def snapshot(self) -> Snapshot:
    n = mujoco.mj_stateSize(self.m, STATE_SPEC)
    buf = np.empty(n)
    mujoco.mj_getState(self.m, self.d, buf, STATE_SPEC)
    return Snapshot(buf, self.last_action.copy(), copy.deepcopy(self.exec),
                    copy.deepcopy(self.rng.bit_generator.state), self.tick, copy.deepcopy(self.pushes),
                    None if self._q_applied is None else self._q_applied.copy())

  def restore(self, s: Snapshot) -> None:
    mujoco.mj_setState(self.m, self.d, s.physics, STATE_SPEC)
    mujoco.mj_forward(self.m, self.d)
    self.last_action = s.last_action.copy()
    self.exec = copy.deepcopy(s.executor)
    self.rng.bit_generator.state = copy.deepcopy(s.rng_state)
    self.tick = s.tick
    self.pushes = copy.deepcopy(s.pushes)
    self._q_applied = None if s.q_applied is None else s.q_applied.copy()
    self.log = []

  # -- stepping ------------------------------------------------------------------------------
  @property
  def t(self) -> float:
    return self.d.time

  def _apply_pushes(self) -> None:
    self.d.xfrc_applied[:] = 0
    for p in self.pushes:
      if p.active(self.d.time):
        b = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + p.body)
        f = p.force_at(self.d.time)
        pt = self.d.xpos[b] + self.d.xmat[b].reshape(3, 3) @ np.asarray(p.offset, float)
        self.d.xfrc_applied[b, :3] += f
        self.d.xfrc_applied[b, 3:] += np.cross(pt - self.d.xipos[b], f)

  def step(self) -> dict:
    """One 50 Hz control tick."""
    self.exec.pop_due(self.t)
    if self.exec.mode is Mode.NOMINAL:
      obs = self.io.observe(self.d, self.last_action, self.exec.twist, self.d.time, self.exec.hands,
                            self.person_rel() if self._uses_person else None)
      a = self.walker(obs)
      q_target = self.io.targets(a)
      if self.action_filter is not None:
        q_target = self.action_filter(q_target, self._q_applied)
        if not getattr(self.action_filter, "observe_raw", False):
          a = (q_target - self.io.meta.default_pos) / self.io.meta.action_scale   # policy sees what was applied
      self._q_applied = q_target.copy()
      self.last_action = a
    else:
      assert self.recovery is not None, "RECOVERY mode needs a recovery controller"
      q_target = self.recovery(self)
    self.io.write_targets(self.d, q_target)
    for _ in range(self.decimation):
      self._apply_pushes()
      for hook in self.pre_substep_hooks:
        hook(self)
      mujoco.mj_step(self.m, self.d)
      for hook in self.substep_hooks:
        hook(self)
    self.tick += 1
    rec = self.record(q_target)
    self.log.append(rec)
    return rec

  # -- measurement ---------------------------------------------------------------------------
  def contacts(self) -> dict:
    """Ground contacts by robot body class, and foot slip speed while loaded."""
    m, d = self.m, self.d
    feet = [False, False]
    fn = [0.0, 0.0]
    f6 = np.zeros(6)
    other = set()
    on_patch = False
    for i in range(d.ncon):
      c = d.contact[i]
      g1, g2 = c.geom1, c.geom2
      if g1 in self.floor_geoms:
        rb = m.geom_bodyid[g2]
      elif g2 in self.floor_geoms:
        rb = m.geom_bodyid[g1]
      else:
        continue
      if self.patch_geom in (g1, g2):
        on_patch = True
      if rb in self.foot_ids:
        j = self.foot_ids.index(rb)
        feet[j] = True
        mujoco.mj_contactForce(m, d, i, f6)
        fn[j] += abs(f6[0])
      elif rb in self.robot_bodies:
        other.add(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, rb).split("/")[-1])
    return {"feet": feet, "foot_fn": fn, "other": sorted(other), "on_patch": on_patch}

  def foot_speed(self) -> np.ndarray:
    v = np.zeros(6)
    out = []
    for b in self.foot_ids:
      mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0)
      out.append(np.linalg.norm(v[3:5]))
    return np.array(out)

  def record(self, q_target: np.ndarray) -> dict:
    d, io = self.d, self.io
    g = io.projected_gravity(d)
    tilt = float(np.degrees(np.arccos(np.clip(-g[2], -1, 1))))
    con = self.contacts()
    frc = np.abs(d.actuator_force)
    sat = frc >= 0.99 * self.act_frc_lim
    return {
      "t": d.time, "mode": self.exec.mode.value, "gen": self.exec.gen,
      "pos": d.qpos[io.root_q:io.root_q + 3].copy(),
      "height": float(d.qpos[io.root_q + 2]), "tilt": tilt,
      "vel_b": d.sensordata[io.s_linvel].copy(), "cmd": self.exec.twist.copy(),
      "feet": con["feet"], "foot_fn": con["foot_fn"], "ground_other": con["other"],
      "foot_speed": self.foot_speed(), "on_patch": con["on_patch"],
      "sat_frac": float(sat.mean()), "sat_any": bool(sat.any()),
      "track_err": float(np.abs(q_target - d.qpos[io.qadr]).max()),
      "push": any(p.active(d.time) for p in self.pushes),
    }

  def fallen(self, rec: dict | None = None) -> str | None:
    rec = rec or self.log[-1]
    if rec["tilt"] > 70.0:
      return "tilt"
    if rec["height"] < 0.45:
      return "height"
    bad = [b for b in rec["ground_other"] if "ankle" not in b]
    if bad:
      return "ground:" + ",".join(bad)
    return None

  # -- convenience ---------------------------------------------------------------------------
  def command(self, twist, t_apply: float | None = None) -> bool:
    return self.exec.submit(TaskCommand(self.exec.gen, self.t if t_apply is None else t_apply,
                                        tuple(twist)))

  def run(self, seconds: float, stop_on_fall: bool = True) -> str | None:
    for _ in range(int(round(seconds / self.ctrl_dt))):
      rec = self.step()
      f = self.fallen(rec)
      if f and stop_on_fall:
        return f
    return None
