"""Phase 2-3: support-aware compliant recovery (mjlab task Humanoid-SupportRecovery-Flat-Unitree-G1).

The calm-r3 walker on a G1 with Dex3 hands, in scenes with a fixed wall and three movable objects
(desk, box, caster chair) of randomized mass and friction, plus a person proxy. A scenario manager
repeatedly places a subset of the objects around the robot (0.35-0.9 m from the pelvis, various
sides), then disturbs the robot through its torso: an impulse (10-45 N s over 0.1 s) or a sustained
ramp-hold force (40-140 N, 1-2.5 s; Phase 3), mostly toward a present object.

What the policy gets beyond the walker's observation (appended, so walker weights load unchanged):
  objects (4 x 10)   per object slot (wall, desk, box, chair): closest point on the object's box to
                     the chest in the pelvis yaw frame (3), outward normal (3), top height above the
                     pelvis (1), support capacity log10(1 + N)/3 (1), rolls flag (1), present (1).
                     Support capacity = horizontal force the object resists at hand height before
                     sliding or tipping: min(mu m g, m g d / h); fixed wall 1000 N; casters mu 0.02.
  disturbance (5)    external force on the torso in the yaw frame (3, /100 N), active flag, time since
                     onset (clipped 1 s). Ground truth here ("privileged L1"); the Phase 1 estimator
                     replaces it for deployment.
  person (3)         nearest person in the yaw frame + present flag.
Extra action (5): per-limb stiffness scale s in [0.3, 1.5] (left arm, right arm, left leg, right leg,
waist), applied as torque-equivalent target q' = q + s (q* - q); 0 output -> s = 1.

Rewards added to the calm-r3 walker's (whose tracking terms reward getting back to the task):
  support        + hand on an object with load within that object's capacity, while disturbed
  overload       - hand load above the object's capacity
  object_motion  - speed of movable objects (do not shove furniture)
  impact         - vulnerability-weighted peak contact force on non-foot bodies above 80 N
  person         - contact force on the person, directly or through an object
  recovery_time  - every step the robot is still tilted / off its commanded velocity after a push
"""

from __future__ import annotations

import inspect
import math
import os
from dataclasses import dataclass

import mujoco
import torch
from mjlab.entity import EntityCfg
from mjlab.envs.mdp.actions.actions import JointPositionAction, JointPositionActionCfg
from mjlab.managers.action_manager import ActionTerm, ActionTermCfg
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.utils.lab_api.math import quat_apply_inverse, yaw_quat

from hsafe.train.person_aware import person_spec

OBJ = ("wall", "desk", "box", "chair")
HALF = {"wall": (0.06, 1.2, 0.9), "desk": (0.3, 0.5, 0.375), "box": (0.22, 0.22, 0.22), "chair": (0.33, 0.33, 0.5)}
TOP = {"wall": 1.8, "desk": 0.75, "box": 0.44, "chair": 0.5}
ROLLS = {"wall": 0.0, "desk": 0.0, "box": 0.0, "chair": 1.0}
BASE_MASS = {"desk": 22.0, "box": 8.0, "chair": 12.0}
MU = {"desk": 0.45, "box": 0.5, "chair": 0.02}
G = 9.81
PARK = 40.0
LIMBS = (r"left_(shoulder|elbow|wrist).*", r"right_(shoulder|elbow|wrist).*", r"left_(hip|knee|ankle).*",
         r"right_(hip|knee|ankle).*", r"waist.*")


# ------------------------------------------------------------------------------------------- objects

def _body(spec, name, free=True):
  b = spec.worldbody.add_body(name=name)
  if free:
    b.add_freejoint()
  return b


def wall_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "wall", free=False)
  hx, hy, hz = HALF["wall"]
  b.add_geom(name="wall_collision", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], pos=[0, 0, hz],
             rgba=[0.75, 0.75, 0.72, 1], friction=[0.8, 0.005, 0.0001])
  return s


def desk_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "desk")
  dx, dy = HALF["desk"][:2]
  b.add_geom(name="desk_top", type=mujoco.mjtGeom.mjGEOM_BOX, size=[dx, dy, 0.02], pos=[0, 0, 0.73], mass=18,
             rgba=[0.55, 0.4, 0.25, 1], friction=[0.8, 0.005, 0.0001])
  for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
    b.add_geom(name=f"desk_leg{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 0.02, 0.355],
               pos=[sx * (dx - 0.03), sy * (dy - 0.03), 0.355], mass=1.0, rgba=[0.3, 0.3, 0.3, 1],
               friction=[MU["desk"], 0.005, 0.0001], priority=1)
  return s


def box_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "box")
  h = HALF["box"]
  b.add_geom(name="box_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=list(h), pos=[0, 0, h[2]], mass=BASE_MASS["box"],
             rgba=[0.75, 0.6, 0.35, 1], friction=[MU["box"], 0.005, 0.0001], priority=1)
  return s


def chair_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "chair")
  for k in range(5):
    a = 2 * math.pi * k / 5
    b.add_geom(name=f"chair_caster{k}", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.025, 0, 0],
               pos=[0.3 * math.cos(a), 0.3 * math.sin(a), 0.025], mass=0.2, priority=2,
               friction=[MU["chair"], 0.001, 0.0001], rgba=[0.1, 0.1, 0.1, 1])
  b.add_geom(name="chair_base", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.05, 0.2, 0], pos=[0, 0, 0.25], mass=3,
             rgba=[0.3, 0.3, 0.3, 1], contype=0, conaffinity=0)
  b.add_geom(name="chair_seat", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.24, 0.24, 0.04], pos=[0, 0, 0.47], mass=5,
             rgba=[0.15, 0.15, 0.18, 1])
  b.add_geom(name="chair_back", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.03, 0.23, 0.25], pos=[-0.23, 0, 0.8],
             mass=3, rgba=[0.15, 0.15, 0.18, 1])
  return s


SPECS = {"wall": wall_spec, "desk": desk_spec, "box": box_spec, "chair": chair_spec}


# ---------------------------------------------------------------------------------- scenario manager

@dataclass(kw_only=True)
class ScenarioCommandCfg(CommandTermCfg):
  entity_name: str = "robot"
  p_present: float = 0.65
  dist: tuple = (0.45, 0.9)
  impulse_Ns: tuple = (10.0, 45.0)
  sustained_N: tuple = (40.0, 140.0)
  p_sustained: float = 0.3
  p_toward_object: float = 0.75
  p_person: float = 0.4
  sustained_hold: tuple = (1.0, 2.5)
  p_hand_pull: float = 0.0              # Phase 3: share of disturbances applied as a pull on one hand
  spin_max: float = 0.0                 # Phase 3: max rotation rate (rad/s) of a sustained force direction

  def build(self, env):
    return ScenarioCommand(self, env)


class ScenarioCommand(CommandTerm):
  """Places objects / person around the robot, then disturbs it; exposes the disturbance."""

  def __init__(self, cfg: ScenarioCommandCfg, env):
    super().__init__(cfg, env)
    n, dev = self.num_envs, self.device
    self.robot = env.scene[cfg.entity_name]
    self.torso = int(self.robot.find_bodies(("torso_link",), preserve_order=True)[0][0])
    self.ents = {k: env.scene[k] for k in OBJ}
    self.person = env.scene["person"]
    self.timer = torch.zeros(n, device=dev)
    self.t_place = torch.full((n,), 0.5, device=dev)
    self.t_push = torch.full((n,), 1e9, device=dev)
    self.t_onset = torch.full((n,), -1e9, device=dev)
    self.dur = torch.zeros(n, device=dev)
    self.ramp = torch.full((n,), 0.05, device=dev)
    self.force_w = torch.zeros(n, 3, device=dev)
    self.applied_w = torch.zeros(n, 3, device=dev)
    self.present = torch.zeros(n, len(OBJ), dtype=torch.bool, device=dev)
    self.person_on = torch.zeros(n, dtype=torch.bool, device=dev)
    self.capacity = torch.zeros(n, len(OBJ), device=dev)
    self.metrics["force"] = torch.zeros(n, device=dev)
    self.tilt0 = torch.zeros(n, device=dev)   # posture tilt just before the latest push
    self.hand_pull = torch.zeros(n, dtype=torch.bool, device=dev)
    self.spin = torch.zeros(n, device=dev)    # rad/s rotation of a sustained force's direction
    self.hand = int(self.robot.find_bodies(("right_wrist_yaw_link",), preserve_order=True)[0][0])
    self.fixed = None        # evaluation: per-env fixed scenario (see set_fixed)

  def set_fixed(self, obj: torch.Tensor, dist: torch.Tensor, toward: torch.Tensor, sustained: torch.Tensor,
                magnitude: torch.Tensor, person: torch.Tensor, t_place: float = 1.0, delay: float = 0.6,
                hand: torch.Tensor | None = None, hold: float = 2.0) -> None:
    """Evaluation mode: env i gets object `obj[i]` (index into OBJ, -1 = none) at `dist[i]` m to the
    robot's left, a push toward (1) or away (0) from it, impulse N s or sustained N `magnitude[i]`, and
    a person behind it if `person[i]`. Placed once at t_place, pushed `delay` s later."""
    self.fixed = {"obj": obj, "dist": dist, "toward": toward, "sustained": sustained, "mag": magnitude,
                  "person": person, "t_place": t_place, "delay": delay, "hold": hold,
                  "hand": hand if hand is not None else torch.zeros_like(person)}

  @property
  def command(self) -> torch.Tensor:
    f_y = quat_apply_inverse(yaw_quat(self.robot.data.root_link_quat_w), self.applied_w)
    active = (self.applied_w.norm(dim=1) > 1.0).float()
    since = torch.clamp(self.timer - self.t_onset, 0.0, 1.0)
    return torch.cat([f_y / 100.0, active[:, None], since[:, None]], 1)

  # placement -----------------------------------------------------------------------------------------
  def _place(self, ids: torch.Tensor) -> None:
    if self.fixed is not None:
      return self._place_fixed(ids)
    n, dev = len(ids), self.device
    pos = self.robot.data.root_link_pos_w[ids]
    q = self.robot.data.root_link_quat_w[ids]
    w, x, y, z = q.unbind(-1)
    yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    self.present[ids] = torch.rand(n, len(OBJ), device=dev) < self.cfg.p_present
    # one sector per object (left, right, front-left / back, front-right) with jitter, shuffled
    sectors = torch.tensor([math.pi / 2, -math.pi / 2, math.pi / 4 + math.pi * 0.7, -math.pi / 4], device=dev)
    perm = torch.argsort(torch.rand(n, len(OBJ), device=dev), 1)
    for k, name in enumerate(OBJ):
      ang = yaw + sectors[perm[:, k]] + (torch.rand(n, device=dev) - 0.5) * 0.6
      d = torch.empty(n, device=dev).uniform_(*self.cfg.dist)
      depth = HALF[name][0]                          # objects face the robot with their local x axis
      c = pos[:, :2] + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (d + depth)[:, None]
      on = self.present[ids, k]
      c = torch.where(on[:, None], c, pos[:, :2] + PARK + 3 * k)
      oy = ang + math.pi                              # local +x points back at the robot
      quat = torch.stack([torch.cos(oy / 2), torch.zeros_like(oy), torch.zeros_like(oy), torch.sin(oy / 2)], 1)
      p3 = torch.cat([c, torch.full((n, 1), 0.002, device=dev)], 1)
      ent = self.ents[name]
      if name == "wall":
        ent.write_mocap_pose_to_sim(torch.cat([p3, quat], 1), env_ids=ids)
      else:
        st = torch.zeros(n, 13, device=dev)
        st[:, :3], st[:, 3:7] = p3, quat
        ent.write_root_state_to_sim(st, env_ids=ids)
    # person: behind a present movable object (on the far side) or beside the robot
    self.person_on[ids] = torch.rand(n, device=dev) < self.cfg.p_person
    pp = pos[:, :2] + PARK + 20
    for k, name in enumerate(OBJ[1:], start=1):
      ent = self.ents[name]
      behind = ent.data.root_link_pos_w[ids, :2]
      dvec = behind - pos[:, :2]
      dvec = dvec / dvec.norm(dim=1, keepdim=True).clamp(min=1e-6)
      cand = behind + dvec * (HALF[name][0] + 0.45)
      use = self.person_on[ids] & self.present[ids, k] & (torch.rand(n, device=dev) < 0.6)
      pp = torch.where(use[:, None], cand, pp)
    pose = torch.zeros(n, 7, device=dev)
    pose[:, :2], pose[:, 3] = pp, 1.0
    self.person.write_mocap_pose_to_sim(pose, env_ids=ids)
    self._capacity(ids)

  def _place_fixed(self, ids: torch.Tensor) -> None:
    f, n, dev = self.fixed, len(ids), self.device
    pos = self.robot.data.root_link_pos_w[ids]
    q = self.robot.data.root_link_quat_w[ids]
    w, x, y, z = q.unbind(-1)
    yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    ang = yaw + math.pi / 2                                   # object to the robot's left
    obj = f["obj"][ids]
    self.present[ids] = False
    for k, name in enumerate(OBJ):
      on = obj == k
      self.present[ids, k] = on
      depth = HALF[name][0]
      c = pos[:, :2] + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (f["dist"][ids] + depth)[:, None]
      c = torch.where(on[:, None], c, pos[:, :2] + PARK + 3 * k)
      oy = ang + math.pi
      quat = torch.stack([torch.cos(oy / 2), torch.zeros_like(oy), torch.zeros_like(oy), torch.sin(oy / 2)], 1)
      p3 = torch.cat([c, torch.full((n, 1), 0.002, device=dev)], 1)
      if name == "wall":
        self.ents[name].write_mocap_pose_to_sim(torch.cat([p3, quat], 1), env_ids=ids)
      else:
        st = torch.zeros(n, 13, device=dev)
        st[:, :3], st[:, 3:7] = p3, quat
        self.ents[name].write_root_state_to_sim(st, env_ids=ids)
    self.person_on[ids] = f["person"][ids] & (obj >= 1)
    far = pos[:, :2] + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (f["dist"][ids] + 2 * 0.33 + 0.45)[:, None]
    pp = torch.where(self.person_on[ids][:, None], far, pos[:, :2] + PARK + 20)
    pose = torch.zeros(n, 7, device=dev)
    pose[:, :2], pose[:, 3] = pp, 1.0
    self.person.write_mocap_pose_to_sim(pose, env_ids=ids)
    self._capacity(ids)

  def _capacity(self, ids: torch.Tensor) -> None:
    model = self._env.sim.model
    for k, name in enumerate(OBJ):
      if name == "wall":
        cap = torch.full((len(ids),), 1000.0, device=self.device)
      else:
        bid = int(self.ents[name].indexing.body_ids[0])
        bm = model.body_mass
        m = (bm[ids, bid] if bm.dim() == 2 else bm[bid].expand(len(ids))).float()
        mu = MU[name]
        h = min(TOP[name], 0.9)
        tip = m * G * min(HALF[name][0], HALF[name][1]) / h
        cap = torch.minimum(mu * m * G, tip)
      self.capacity[ids, k] = cap.clamp(max=1000.0)

  # disturbances --------------------------------------------------------------------------------------
  def _start_push(self, ids: torch.Tensor) -> None:
    if self.fixed is not None:
      f, n, dev = self.fixed, len(ids), self.device
      q = self.robot.data.root_link_quat_w[ids]
      w, x, y, z = q.unbind(-1)
      yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
      ang = yaw + math.pi / 2 + torch.where(f["toward"][ids], 0.0, math.pi)
      sus = f["sustained"][ids]
      mag = torch.where(sus, f["mag"][ids], f["mag"][ids] / 0.1)
      self.force_w[ids] = torch.stack([torch.cos(ang), torch.sin(ang), torch.zeros_like(ang)], 1) * mag[:, None]
      self.dur[ids] = torch.where(sus, torch.full((n,), float(f["hold"]), device=dev), torch.full((n,), 0.1, device=dev))
      self.hand_pull[ids] = f["hand"][ids]
      self.spin[ids] = 0.0
      self.ramp[ids] = torch.where(sus, torch.full((n,), 0.25, device=dev), torch.full((n,), 0.01, device=dev))
      self.t_onset[ids] = self.timer[ids]
      self.tilt0[ids] = self.robot.data.projected_gravity_b[ids, :2].norm(dim=1)
      return
    n, dev = len(ids), self.device
    pos = self.robot.data.root_link_pos_w[ids, :2]
    ang = torch.rand(n, device=dev) * 2 * math.pi
    toward = torch.rand(n, device=dev) < self.cfg.p_toward_object
    # pick a random present object and aim at it
    score = torch.rand(n, len(OBJ), device=dev) * self.present[ids].float()
    k = score.argmax(1)
    has = self.present[ids].any(1) & toward
    tgt = torch.stack([self.ents[nm].data.root_link_pos_w[ids, :2] for nm in OBJ], 1)[torch.arange(n), k]
    dvec = tgt - pos
    ang = torch.where(has, torch.atan2(dvec[:, 1], dvec[:, 0]) + (torch.rand(n, device=dev) - 0.5) * 0.5, ang)
    sustained = torch.rand(n, device=dev) < self.cfg.p_sustained
    J = torch.empty(n, device=dev).uniform_(*self.cfg.impulse_Ns)
    Fs = torch.empty(n, device=dev).uniform_(*self.cfg.sustained_N)
    dur = torch.where(sustained, torch.empty(n, device=dev).uniform_(*self.cfg.sustained_hold),
                      torch.full((n,), 0.1, device=dev))
    mag = torch.where(sustained, Fs, J / 0.1)
    self.force_w[ids] = torch.stack([torch.cos(ang), torch.sin(ang), torch.zeros_like(ang)], 1) * mag[:, None]
    self.hand_pull[ids] = sustained & (torch.rand(n, device=dev) < self.cfg.p_hand_pull)
    self.spin[ids] = torch.where(sustained, (torch.rand(n, device=dev) * 2 - 1) * self.cfg.spin_max,
                                 torch.zeros(n, device=dev))
    self.dur[ids] = dur
    self.ramp[ids] = torch.where(sustained, torch.full((n,), 0.25, device=dev), torch.full((n,), 0.01, device=dev))
    self.t_onset[ids] = self.timer[ids]
    self.tilt0[ids] = self.robot.data.projected_gravity_b[ids, :2].norm(dim=1)

  def _park(self, ids: torch.Tensor) -> None:
    """Episode start: no objects or person near the robot until the scenario places them."""
    n, dev = len(ids), self.device
    base = self.robot.data.root_link_pos_w[ids, :2] + PARK
    for k, name in enumerate(OBJ):
      p3 = torch.cat([base + 3 * k, torch.full((n, 1), 0.002, device=dev)], 1)
      quat = torch.zeros(n, 4, device=dev)
      quat[:, 0] = 1
      if name == "wall":
        self.ents[name].write_mocap_pose_to_sim(torch.cat([p3, quat], 1), env_ids=ids)
      else:
        st = torch.zeros(n, 13, device=dev)
        st[:, :3], st[:, 3:7] = p3, quat
        self.ents[name].write_root_state_to_sim(st, env_ids=ids)
    pose = torch.zeros(n, 7, device=dev)
    pose[:, :2], pose[:, 3] = base + 20, 1.0
    self.person.write_mocap_pose_to_sim(pose, env_ids=ids)
    self.present[ids] = False
    self.person_on[ids] = False

  def _resample_command(self, env_ids: torch.Tensor) -> None:
    self._park(env_ids)
    self.timer[env_ids] = 0.0
    self.t_place[env_ids] = torch.empty(len(env_ids), device=self.device).uniform_(0.3, 1.0)
    if self.fixed is not None:
      self.t_place[env_ids] = self.fixed["t_place"]
    self.t_push[env_ids] = 1e9
    self.t_onset[env_ids] = -1e9
    self.force_w[env_ids] = 0.0

  def _update_command(self) -> None:
    self.timer += self._env.step_dt
    place = (self.timer >= self.t_place).nonzero(as_tuple=False).flatten()
    if len(place):
      self._place(place)
      if self.fixed is not None:
        self.t_push[place] = self.timer[place] + self.fixed["delay"]
        self.t_place[place] = 1e9
      else:
        self.t_push[place] = self.timer[place] + torch.empty(len(place), device=self.device).uniform_(0.3, 0.8)
        self.t_place[place] = self.timer[place] + torch.empty(len(place), device=self.device).uniform_(4.0, 6.0)
    push = (self.timer >= self.t_push).nonzero(as_tuple=False).flatten()
    if len(push):
      self._start_push(push)
      self.t_push[push] = 1e9
    u = self.timer - self.t_onset
    s = torch.clamp(torch.minimum(u / self.ramp, (self.dur - u) / self.ramp), 0.0, 1.0)
    s = torch.where((u >= 0) & (u < self.dur), s, torch.zeros_like(s))
    # slowly rotating direction for sustained forces (a person steering / leaning)
    rot = self.spin * self._env.step_dt * (s > 0).float()
    c, sn = torch.cos(rot), torch.sin(rot)
    fx, fy = self.force_w[:, 0].clone(), self.force_w[:, 1].clone()
    self.force_w[:, 0], self.force_w[:, 1] = c * fx - sn * fy, sn * fx + c * fy
    self.applied_w = self.force_w * s[:, None]
    on_torso = (~self.hand_pull)[:, None].float()
    zero = torch.zeros_like(self.applied_w)
    self.robot.write_external_wrench_to_sim(torch.stack([self.applied_w * on_torso, self.applied_w * (1 - on_torso)], 1),
                                            torch.stack([zero, zero], 1), body_ids=[self.torso, self.hand])
    self.metrics["force"] = self.applied_w.norm(dim=1)

  def _update_metrics(self) -> None:
    pass


# --------------------------------------------------------------------------------------- stiffness

@dataclass(kw_only=True)
class LimbStiffnessActionCfg(ActionTermCfg):
  entity_name: str = "robot"

  def build(self, env):
    return LimbStiffnessAction(self, env)


class LimbStiffnessAction(ActionTerm):
  """5 raw actions -> per-limb stiffness scale s = clip(1 + 0.5 a, 0.3, 1.5); read by the joint action."""

  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    self._raw = torch.zeros(self.num_envs, len(LIMBS), device=self.device)
    self.scale = torch.ones_like(self._raw)

  @property
  def action_dim(self) -> int:
    return len(LIMBS)

  @property
  def raw_action(self) -> torch.Tensor:
    return self._raw

  def process_actions(self, actions: torch.Tensor) -> None:
    self._raw[:] = actions
    if os.environ.get("SUPPORT_FIXED_STIFFNESS") == "1":     # ablation: nominal gains
      self.scale = torch.ones_like(actions)
    else:
      self.scale = torch.clamp(1.0 + 0.5 * actions, 0.3, 1.5)

  def apply_actions(self) -> None:
    pass

  def reset(self, env_ids=None) -> None:
    self._raw[env_ids] = 0.0
    self.scale[env_ids] = 1.0


@dataclass(kw_only=True)
class StiffJointPositionActionCfg(JointPositionActionCfg):
  def build(self, env):
    return StiffJointPositionAction(self, env)


class StiffJointPositionAction(JointPositionAction):
  """Joint position action whose P-gain is scaled per limb: target' = q + s (target - q)."""

  def __init__(self, cfg, env):
    super().__init__(cfg=cfg, env=env)
    import re
    names = self.target_names
    self._limb = torch.full((len(names),), -1, dtype=torch.long, device=self.device)
    for i, nm in enumerate(names):
      for k, pat in enumerate(LIMBS):
        if re.fullmatch(pat, nm):
          self._limb[i] = k
    self._stiff = None

  def apply_actions(self) -> None:
    if self._stiff is None:
      self._stiff = self._env.action_manager.get_term("stiffness")
    s = torch.ones_like(self._processed_actions)
    has = self._limb >= 0
    s[:, has] = self._stiff.scale[:, self._limb[has]]
    q = self._entity.data.joint_pos[:, self._target_ids]
    encoder_bias = self._entity.data.encoder_bias[:, self._target_ids]
    target = q + s * (self._processed_actions - q) - encoder_bias
    self._entity.set_joint_position_target(target, joint_ids=self._target_ids)


# ---------------------------------------------------------------------------------- observations

def _chest(env):
  r = env.scene["robot"]
  return r.data.root_link_pos_w + torch.tensor([0.0, 0.0, 0.3], device=env.device)


def objects_obs(env, term: str = "scenario") -> torch.Tensor:
  sc = env.command_manager.get_term(term)
  r = env.scene["robot"]
  qy = yaw_quat(r.data.root_link_quat_w)
  chest = _chest(env)
  out = []
  for k, name in enumerate(OBJ):
    ent = env.scene[name]
    c = ent.data.root_link_pos_w.clone()
    hz = HALF[name][2]
    c[:, 2] += hz
    oq = ent.data.root_link_quat_w
    local = quat_apply_inverse(oq, chest - c)
    h = torch.tensor(HALF[name], device=env.device)
    clamped = torch.maximum(torch.minimum(local, h), -h)
    from mjlab.utils.lab_api.math import quat_apply
    p = c + quat_apply(oq, clamped)
    rel = quat_apply_inverse(qy, p - chest)
    nrm = quat_apply_inverse(qy, chest - p)
    nrm = nrm / nrm.norm(dim=1, keepdim=True).clamp(min=1e-6)
    top = (ent.data.root_link_pos_w[:, 2] + TOP[name] - r.data.root_link_pos_w[:, 2])[:, None]
    cap = torch.log10(1 + sc.capacity[:, k:k + 1]) / 3.0
    rolls = torch.full_like(cap, ROLLS[name])
    on = sc.present[:, k:k + 1].float()
    if os.environ.get("SUPPORT_NO_CAPACITY") == "1":       # ablation: geometry only
      cap, rolls = torch.zeros_like(cap), torch.zeros_like(rolls)
    feat = torch.cat([torch.clamp(rel, -3, 3), nrm, top, cap, rolls, on], 1) * on
    out.append(feat)
  o = torch.cat(out, 1)
  return torch.zeros_like(o) if os.environ.get("SUPPORT_NO_OBJECTS") == "1" else o   # ablation: blind


def disturbance_obs(env) -> torch.Tensor:
  return env.command_manager.get_term("scenario").command


def person_obs(env) -> torch.Tensor:
  sc = env.command_manager.get_term("scenario")
  r, p = env.scene["robot"], env.scene["person"]
  d = p.data.root_link_pos_w - r.data.root_link_pos_w
  d[:, 2] = 0
  rel = quat_apply_inverse(yaw_quat(r.data.root_link_quat_w), d)[:, :2]
  near = (rel.norm(dim=1) < 3.0) & sc.person_on
  return torch.cat([torch.clamp(rel, -3, 3) * near[:, None], near[:, None].float()], 1)


# ------------------------------------------------------------------------------------------ rewards

def _netforce(env, name):
  return env.scene[name].data.force.norm(dim=-1).sum(-1)


def _disturbed(env):
  sc = env.command_manager.get_term("scenario")
  return (sc.timer - sc.t_onset) < 2.5


def support_reward(env) -> torch.Tensor:
  sc = env.command_manager.get_term("scenario")
  tot = torch.zeros(env.num_envs, device=env.device)
  for k, name in enumerate(OBJ):
    for side in ("left", "right"):
      f = _netforce(env, f"hand_{side}_{name}")
      ok = (f > 5.0) & (f <= sc.capacity[:, k]) & sc.present[:, k]
      tot += ok.float()
  return tot * _disturbed(env).float()


def overload_penalty(env) -> torch.Tensor:
  sc = env.command_manager.get_term("scenario")
  tot = torch.zeros(env.num_envs, device=env.device)
  for k, name in enumerate(OBJ):
    for side in ("left", "right"):
      f = _netforce(env, f"hand_{side}_{name}")
      tot += torch.relu(f - sc.capacity[:, k]) / 50.0
  return torch.clamp(tot, max=20.0)


def object_motion_penalty(env) -> torch.Tensor:
  sc = env.command_manager.get_term("scenario")
  tot = torch.zeros(env.num_envs, device=env.device)
  for k, name in enumerate(OBJ[1:], start=1):
    v = env.scene[name].data.root_link_lin_vel_w[:, :2].norm(dim=1)
    tot += torch.clamp(v, max=3.0) * sc.present[:, k]
  return tot


IMPACT_W = {"pelvis": 3.0, "torso_link": 5.0, "left_knee_link": 1.0, "right_knee_link": 1.0,
            "left_elbow_link": 1.0, "right_elbow_link": 1.0, "left_shoulder_roll_link": 2.0,
            "right_shoulder_roll_link": 2.0}


IMPACT_SOURCES = ("ground",) + OBJ + ("person",)


def impact_forces(env) -> torch.Tensor:
  """B x n_bodies: contact force on each vulnerable body from the ground, objects or person."""
  return sum(env.scene[f"impact_{k}"].data.force.norm(dim=-1) for k in IMPACT_SOURCES)


def impact_penalty(env) -> torch.Tensor:
  f = impact_forces(env)
  w = torch.tensor(list(IMPACT_W.values()), device=env.device)
  return torch.clamp((torch.relu(f - 80.0) / 100.0 * w).sum(1), max=50.0)


def person_penalty(env) -> torch.Tensor:
  tot = _netforce(env, "person_robot")
  for name in OBJ[1:]:
    tot = tot + _netforce(env, f"person_{name}")
  return torch.clamp(tot / 100.0, max=20.0)


def recovery_time_penalty(env) -> torch.Tensor:
  r = env.scene["robot"]
  sc = env.command_manager.get_term("scenario")
  tilt = (r.data.projected_gravity_b[:, :2].norm(dim=1) - sc.tilt0).abs()
  cmd = env.command_manager.get_command("twist")
  v = quat_apply_inverse(yaw_quat(r.data.root_link_quat_w), r.data.root_link_lin_vel_w)[:, :2]
  off = (tilt > 0.15) | ((v - cmd[:, :2]).norm(dim=1) > 0.4)
  return (off & _disturbed(env)).float()


ADMITTANCE_B = 150.0      # N s / m: yield velocity = F / B under sustained force
YIELD_VMAX = 0.5


def yield_reward(env) -> torch.Tensor:
  """Phase 3: under a sustained force, move with it like a damper (v = v_task + F/B, capped) instead of
  fighting it; zero when no sustained force acts."""
  sc = env.command_manager.get_term("scenario")
  r = env.scene["robot"]
  sustained = (sc.dur > 0.5) & (sc.applied_w.norm(dim=1) > 10.0)
  qy = yaw_quat(r.data.root_link_quat_w)
  f_y = quat_apply_inverse(qy, sc.applied_w)[:, :2]
  v_yield = f_y / ADMITTANCE_B
  v_yield = v_yield * torch.clamp(YIELD_VMAX / v_yield.norm(dim=1, keepdim=True).clamp(min=1e-6), max=1.0)
  cmd = env.command_manager.get_command("twist")[:, :2]
  v = quat_apply_inverse(qy, r.data.root_link_lin_vel_w)[:, :2]
  err = (v - cmd - v_yield).norm(dim=1)
  return torch.exp(-(err / 0.25) ** 2) * sustained.float()


# ------------------------------------------------------------------------------------------ env cfg

def support_env_cfg(play: bool = False):
  from humanoid_carry_mjlab.env_cfg_stage1 import unitree_g1_bimanual_reach_flat_env_cfg
  from hsafe.robots.g1_dex3 import maybe_use_dex3
  from hsafe.train.calm import calm_env_cfg
  cfg = calm_env_cfg(play=play)                       # calm-r3 smoothness levels via CALM_SCALE
  cfg.commands.pop("torso_disturbance", None)          # the scenario manager owns disturbances
  from mjlab.entity.entity import EntityCfg as _E
  for k, name in enumerate(OBJ):           # created parked far from the robot (placed by the scenario)
    cfg.scene.entities[name] = EntityCfg(spec_fn=SPECS[name],
                                         init_state=_E.InitialStateCfg(pos=(PARK + 3 * k, PARK, 0.002)))
  cfg.scene.entities["person"] = EntityCfg(spec_fn=person_spec,
                                           init_state=_E.InitialStateCfg(pos=(PARK + 20, PARK, 0.0)))
  from mjlab.envs.mdp.terminations import nan_detection
  from mjlab.managers.termination_manager import TerminationTermCfg
  cfg.terminations["nan"] = TerminationTermCfg(func=nan_detection, time_out=False)   # reset diverged envs
  cfg.sim.njmax = max(int(cfg.sim.njmax or 0), 4000)      # Dex3 fingers + furniture: many contacts
  cfg.sim.nconmax = max(int(cfg.sim.nconmax or 0), 800)
  phase3 = os.environ.get("SUPPORT_PHASE", "2") == "3"
  cfg.commands["scenario"] = ScenarioCommandCfg(
    resampling_time_range=(1e9, 1e9),
    p_sustained=float(os.environ.get("SUPPORT_P_SUSTAINED", "0.7" if phase3 else "0.3")),
    sustained_N=(20.0, 150.0) if phase3 else (40.0, 140.0),
    sustained_hold=(2.0, 5.0) if phase3 else (1.0, 2.5),
    p_hand_pull=0.3 if phase3 else 0.0, spin_max=0.3 if phase3 else 0.0)
  # randomized object physics (mass+inertia via pseudo-inertia; friction of the box)
  for name, rng in (("desk", (-0.35, 0.55)), ("box", (-0.7, 0.35)), ("chair", (-0.2, 0.2))):
    cfg.events[f"mass_{name}"] = EventTermCfg(
      func=__import__("mjlab.envs.mdp.dr", fromlist=["pseudo_inertia"]).pseudo_inertia, mode="startup",
      params={"alpha_range": rng, "asset_cfg": SceneEntityCfg(name)})
  # sensors: hands x objects, impact on vulnerable bodies, person contacts
  sensors = []
  for side in ("left", "right"):
    for name in OBJ:
      sensors.append(ContactSensorCfg(
        name=f"hand_{side}_{name}", primary=ContactMatch(mode="subtree", pattern=f"{side}_wrist_yaw_link", entity="robot"),
        secondary=ContactMatch(mode="subtree", pattern=name, entity=name), fields=("found", "force"),
        reduce="netforce", num_slots=1))
  for src in IMPACT_SOURCES:
    sec = (ContactMatch(mode="body", pattern="terrain") if src == "ground" else
           ContactMatch(mode="body", pattern="person", entity="person") if src == "person" else
           ContactMatch(mode="subtree", pattern=src, entity=src))
    sensors.append(ContactSensorCfg(
      name=f"impact_{src}", primary=ContactMatch(mode="body", pattern=tuple(IMPACT_W), entity="robot"),
      secondary=sec, fields=("found", "force"), reduce="netforce", num_slots=1))
  sensors.append(ContactSensorCfg(
    name="person_robot", primary=ContactMatch(mode="subtree", pattern="pelvis", entity="robot"),
    secondary=ContactMatch(mode="body", pattern="person", entity="person"), fields=("found", "force"),
    reduce="netforce", num_slots=1))
  for name in OBJ[1:]:
    sensors.append(ContactSensorCfg(
      name=f"person_{name}", primary=ContactMatch(mode="subtree", pattern=name, entity=name),
      secondary=ContactMatch(mode="body", pattern="person", entity="person"), fields=("found", "force"),
      reduce="netforce", num_slots=1))
  cfg.scene.sensors = (cfg.scene.sensors or ()) + tuple(sensors)
  # actions: stiffness-scaled joint targets + per-limb stiffness
  old = cfg.actions["joint_pos"]
  import dataclasses
  kw = {f.name: getattr(old, f.name) for f in dataclasses.fields(old) if f.init and hasattr(old, f.name)}
  kw.pop("alpha", None)
  cfg.actions["joint_pos"] = StiffJointPositionActionCfg(**kw)
  cfg.actions["stiffness"] = LimbStiffnessActionCfg()
  # observations (appended: walker weights load unchanged)
  for group in ("actor", "critic"):
    t = cfg.observations[group].terms
    t["objects"] = ObservationTermCfg(func=objects_obs)
    t["disturbance"] = ObservationTermCfg(func=disturbance_obs)
    t["person"] = ObservationTermCfg(func=person_obs)
  w = lambda k, d: float(os.environ.get(k, d))
  cfg.rewards["support"] = RewardTermCfg(func=support_reward, weight=w("SUPPORT_W", "0.5"))
  cfg.rewards["overload"] = RewardTermCfg(func=overload_penalty, weight=-w("OVERLOAD_W", "1.0"))
  cfg.rewards["object_motion"] = RewardTermCfg(func=object_motion_penalty, weight=-w("OBJMOTION_W", "2.0"))
  cfg.rewards["impact"] = RewardTermCfg(func=impact_penalty, weight=-w("IMPACT_W", "1.0"))
  cfg.rewards["person"] = RewardTermCfg(func=person_penalty, weight=-w("PERSON_W", "2.0"))
  cfg.rewards["recovery_time"] = RewardTermCfg(func=recovery_time_penalty, weight=-w("RECOVERY_W", "0.5"))
  if phase3:
    cfg.rewards["yield"] = RewardTermCfg(func=yield_reward, weight=w("YIELD_W", "1.0"))
  # containment: a diverged env must not crash training; nan_detection then resets it
  for group in ("actor", "critic"):
    for t in cfg.observations[group].terms.values():
      if inspect.isfunction(t.func):
        t.func = _finite(t.func, 100.0)
  for t in cfg.rewards.values():
    if inspect.isfunction(t.func):
      t.func = _finite(t.func, 1e3)
  del unitree_g1_bimanual_reach_flat_env_cfg, maybe_use_dex3
  return cfg


def _finite(fn, bound):
  def wrapped(env, *args, **kwargs):
    return torch.nan_to_num(fn(env, *args, **kwargs), nan=0.0, posinf=bound, neginf=-bound)
  wrapped.__name__ = getattr(fn, "__name__", "term")
  return wrapped


def register() -> None:
  from mjlab.tasks.registry import register_mjlab_task

  from humanoid_carry_mjlab.rl.runner import BimanualReachOnPolicyRunner
  from humanoid_carry_mjlab.rl_cfg import humanoid_bimanual_reach_ppo_runner_cfg

  register_mjlab_task(
    task_id="Humanoid-SupportRecovery-Flat-Unitree-G1",
    env_cfg=support_env_cfg(),
    play_env_cfg=support_env_cfg(play=True),
    rl_cfg=humanoid_bimanual_reach_ppo_runner_cfg(),
    runner_cls=BimanualReachOnPolicyRunner,
  )
