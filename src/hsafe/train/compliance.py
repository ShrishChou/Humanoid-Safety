"""Compliance-first safe control (mjlab task Humanoid-Compliance-Flat-Unitree-G1).

Architecture: an admittance outer loop turns the external force F on the robot (true force here,
the Phase 1 fused estimate in deployment; COMPLIANCE_FORCE=estimated adds its latency/noise) and a
commanded impedance (M, D, K) into a compliant velocity command for the walker

      M x_ddot + D x_dot + K x = F_xy            v_cmd = v_task + x_dot

so the robot gives way like a spring-damper (K = 0: walks with the force; K > 0: returns to its
path), and the learned policy tracks that command while the force acts on it. When the body touches
a support in the yield path (stage >= 2), the reference stops there: the support carries the load.

Safety priorities, in the reward and terminations:
  1. people   contact force on a person, directly or through a pushed object        (largest)
  2. robot    damage = vulnerable body hit > 400 N or head/torso on the ground -> episode ends with
              a large penalty; vulnerability-weighted impact; a soft, controlled descent is NOT a
              failure (it costs time on the ground, episode ends after 1.5 s down)
  3. task     tracking the compliant command (inherited velocity/hand tracking), offset tracking,
              smoothness (calm-r3), alive bonus (keeps every step worth living)

Stages (COMPLIANCE_STAGE): 1 open floor; 2 + wall/desk in the yield path; 3 + movable box/chair with
a person behind.
"""

from __future__ import annotations

import inspect
import math
import os
from dataclasses import dataclass

import torch
from mjlab.entity import EntityCfg
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.utils.lab_api.math import quat_apply_inverse, yaw_quat

from hsafe.train.person_aware import person_spec as _rigid_person_spec
from hsafe.train.support import (HALF, IMPACT_W, MU, OBJ, PARK, SPECS, TOP, LimbStiffnessActionCfg,
                                 StiffJointPositionActionCfg, _finite)

ROBOT_MASS = 34.4
VULNERABLE = ("pelvis", "torso_link")
DAMAGE_N = 400.0


def _yaw(q):
  w, x, y, z = q.unbind(-1)
  return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


@dataclass(kw_only=True)
class ComplianceCommandCfg(CommandTermCfg):
  entity_name: str = "robot"
  stage: int = 1
  force_obs: str = "true"                 # "true" | "estimated" (Phase 1-like latency / noise / misses)
  impulse_Ns: tuple = (5.0, 40.0)
  sustained_N: tuple = (20.0, 150.0)
  hand_N: tuple = (5.0, 60.0)
  p_impulse: float = 0.4
  p_hand: float = 0.2
  K: tuple = (0.0, 300.0)                 # N/m, torso
  zeta: tuple = (0.7, 1.5)                # damping ratio (K > 0); for K = 0, D from D_free
  D_free: tuple = (80.0, 250.0)           # N s/m when K = 0 (pure admittance)
  p_K0: float = 0.3
  v_task: tuple = (0.0, 0.6)
  p_object: float = 0.6
  p_person: float = 0.4

  def build(self, env):
    return ComplianceCommand(self, env)


class ComplianceCommand(CommandTerm):
  def __init__(self, cfg: ComplianceCommandCfg, env):
    super().__init__(cfg, env)
    n, dev = self.num_envs, self.device
    self.robot = env.scene[cfg.entity_name]
    self.torso = int(self.robot.find_bodies(("torso_link",), preserve_order=True)[0][0])
    self.hands = [int(self.robot.find_bodies((f"{s}_wrist_yaw_link",), preserve_order=True)[0][0]) for s in ("left", "right")]
    self.ents = {k: env.scene[k] for k in OBJ} if cfg.stage >= 2 else {}
    self.person = env.scene["person"] if cfg.stage >= 3 else None
    z = lambda *s: torch.zeros(*s, device=dev)
    self.timer, self.t_next, self.t_onset = z(n), torch.full((n,), 1.0, device=dev), torch.full((n,), -1e9, device=dev)
    self.dur, self.ramp = z(n), torch.full((n,), 0.05, device=dev)
    self.force_w, self.applied_w = z(n, 3), z(n, 3)
    self.where = torch.zeros(n, dtype=torch.long, device=dev)       # 0 torso, 1 left hand, 2 right hand
    self.K, self.D, self.M = z(n), z(n), torch.full((n,), ROBOT_MASS, device=dev)
    self.x_ref, self.v_ref = z(n, 2), z(n, 2)                       # world-frame offset / velocity
    self.x_act = z(n, 2)                                            # actual offset from the task path
    self.v_task = z(n)
    self.present = torch.zeros(n, len(OBJ), dtype=torch.bool, device=dev)
    self.capacity = z(n, len(OBJ))
    self.person_on = torch.zeros(n, dtype=torch.bool, device=dev)
    self.supported = torch.zeros(n, dtype=torch.bool, device=dev)
    self.down_time = z(n)
    self.f_hist = z(n, 15, 3)                                       # for the "estimated" force model
    self.f_obs = z(n, 3)
    self.metrics["force"] = z(n)
    self.metrics["ref_speed"] = z(n)
    self.fixed = None

  def set_fixed(self, K, D, kind, mag, ang, v_task, obj=None, dist=None, person=None, onset: float = 1.5,
                hold: float = 3.0) -> None:
    """Evaluation: env i gets impedance (K, D), one disturbance at `onset` s (kind 0 torso impulse N s,
    1 torso sustained N, 2 right-hand sustained N) in direction `ang` (rad, robot frame), task speed
    v_task, and (stage >= 2) object `obj` (index into OBJ, -1 none) at `dist` m in the push direction,
    person behind it if `person`."""
    self.fixed = dict(K=K, D=D, kind=kind, mag=mag, ang=ang, v_task=v_task, obj=obj, dist=dist, person=person,
                      onset=onset, hold=hold)

  # observation of the commanded impedance and the (estimated) force, robot yaw frame
  @property
  def command(self) -> torch.Tensor:
    qy = yaw_quat(self.robot.data.root_link_quat_w)
    f = quat_apply_inverse(qy, self.f_obs)
    imp = torch.stack([self.K / 300.0, self.D / 300.0, (self.K == 0).float()], 1)
    return torch.cat([f / 100.0, imp], 1)

  def _resample_command(self, env_ids: torch.Tensor) -> None:
    n, dev = len(env_ids), self.device
    self.timer[env_ids] = 0
    self.t_next[env_ids] = torch.empty(n, device=dev).uniform_(1.0, 2.5)
    self.t_onset[env_ids] = -1e9
    self.force_w[env_ids] = 0
    self.x_ref[env_ids] = 0
    self.v_ref[env_ids] = 0
    self.x_act[env_ids] = 0
    self.supported[env_ids] = False
    self.down_time[env_ids] = 0
    self.f_hist[env_ids] = 0
    k0 = torch.rand(n, device=dev) < self.cfg.p_K0
    K = torch.empty(n, device=dev).uniform_(*self.cfg.K)
    self.K[env_ids] = torch.where(k0, torch.zeros_like(K), K)
    zeta = torch.empty(n, device=dev).uniform_(*self.cfg.zeta)
    D_k = 2 * zeta * torch.sqrt(self.K[env_ids].clamp(min=1.0) * ROBOT_MASS)
    D_0 = torch.empty(n, device=dev).uniform_(*self.cfg.D_free)
    self.D[env_ids] = torch.where(k0, D_0, D_k)
    self.v_task[env_ids] = torch.where(torch.rand(n, device=dev) < 0.3, torch.zeros(n, device=dev),
                                       torch.empty(n, device=dev).uniform_(*self.cfg.v_task))
    if self.ents:
      self._park(env_ids)
    if self.fixed is not None:
      f = self.fixed
      self.K[env_ids], self.D[env_ids], self.v_task[env_ids] = f["K"][env_ids], f["D"][env_ids], f["v_task"][env_ids]
      self.t_next[env_ids] = f["onset"]

  def _robot_xy(self, ids):
    """Robot xy, with a non-finite pose (blown-up step) replaced by the env origin."""
    pos = self.robot.data.root_link_pos_w[ids, :2]
    return torch.where(torch.isfinite(pos), pos, self._env.scene.env_origins[ids, :2])

  def _park(self, ids):
    n, dev = len(ids), self.device
    # relative to the env origin, never the robot: at reset the robot pose can still be the NaN of a
    # blown-up step, which used to write NaN poses into every object and the person and re-poison
    # the env on every reset (C3: a few envs stuck in 1-step NaN episodes, mean length ~150)
    base = self._env.scene.env_origins[ids, :2] + PARK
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
    self.present[ids] = False
    if self.person is not None:
      pose = torch.zeros(n, 7, device=dev)
      pose[:, :2], pose[:, 3] = base + 20, 1.0
      self.person.write_mocap_pose_to_sim(pose, env_ids=ids)
      self.person_on[ids] = False

  # disturbances and objects in the yield path ------------------------------------------------------
  def _start(self, ids: torch.Tensor) -> None:
    if self.fixed is not None:
      return self._start_fixed(ids)
    n, dev = len(ids), self.device
    yaw = _yaw(self.robot.data.root_link_quat_w[ids])
    ang = yaw + torch.rand(n, device=dev) * 2 * math.pi
    r = torch.rand(n, device=dev)
    imp = r < self.cfg.p_impulse
    hand = (r >= self.cfg.p_impulse) & (r < self.cfg.p_impulse + self.cfg.p_hand)
    J = torch.empty(n, device=dev).uniform_(*self.cfg.impulse_Ns)
    Fs = torch.empty(n, device=dev).uniform_(*self.cfg.sustained_N)
    Fh = torch.empty(n, device=dev).uniform_(*self.cfg.hand_N)
    mag = torch.where(imp, J / 0.1, torch.where(hand, Fh, Fs))
    self.force_w[ids] = torch.stack([torch.cos(ang), torch.sin(ang), torch.zeros_like(ang)], 1) * mag[:, None]
    self.dur[ids] = torch.where(imp, torch.full((n,), 0.1, device=dev), torch.empty(n, device=dev).uniform_(1.0, 4.0))
    self.ramp[ids] = torch.where(imp, torch.full((n,), 0.01, device=dev), torch.empty(n, device=dev).uniform_(0.1, 0.5))
    self.where[ids] = torch.where(hand, 1 + (torch.rand(n, device=dev) < 0.5).long(), torch.zeros(n, dtype=torch.long, device=dev))
    self.t_onset[ids] = self.timer[ids]
    self.supported[ids] = False
    self.x_ref[ids], self.v_ref[ids], self.x_act[ids] = 0.0, 0.0, 0.0     # offsets measured from this onset
    if self.ents:
      self._place_in_path(ids, ang)

  def _start_fixed(self, ids):
    f, n, dev = self.fixed, len(ids), self.device
    ang = _yaw(self.robot.data.root_link_quat_w[ids]) + f["ang"][ids]
    kind = f["kind"][ids]
    imp = kind == 0
    mag = torch.where(imp, f["mag"][ids] / 0.1, f["mag"][ids])
    self.force_w[ids] = torch.stack([torch.cos(ang), torch.sin(ang), torch.zeros_like(ang)], 1) * mag[:, None]
    self.dur[ids] = torch.where(imp, torch.full((n,), 0.1, device=dev), torch.full((n,), f["hold"], device=dev))
    self.ramp[ids] = torch.where(imp, torch.full((n,), 0.01, device=dev), torch.full((n,), 0.25, device=dev))
    self.where[ids] = torch.where(kind == 2, torch.full((n,), 2, dtype=torch.long, device=dev),
                                  torch.zeros(n, dtype=torch.long, device=dev))
    self.t_onset[ids] = self.timer[ids]
    self.t_next[ids] = 1e9
    self.supported[ids] = False
    self.x_ref[ids], self.v_ref[ids], self.x_act[ids] = 0.0, 0.0, 0.0
    if self.ents and f["obj"] is not None:
      self._park(ids)
      pos = self._robot_xy(ids)
      for k, name in enumerate(OBJ):
        use = f["obj"][ids] == k
        self.present[ids, k] = use
        c = pos + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (f["dist"][ids] + HALF[name][0])[:, None]
        c = torch.where(use[:, None], c, self._env.scene.env_origins[ids, :2] + PARK + 3 * k)
        oy = ang + math.pi
        quat = torch.stack([torch.cos(oy / 2), torch.zeros_like(oy), torch.zeros_like(oy), torch.sin(oy / 2)], 1)
        p3 = torch.cat([c, torch.full((n, 1), 0.002, device=dev)], 1)
        if name == "wall":
          self.ents[name].write_mocap_pose_to_sim(torch.cat([p3, quat], 1), env_ids=ids)
        else:
          st = torch.zeros(n, 13, device=dev)
          st[:, :3], st[:, 3:7] = p3, quat
          self.ents[name].write_root_state_to_sim(st, env_ids=ids)
      self._capacity(ids)
      if self.person is not None and f["person"] is not None:
        self.person_on[ids] = f["person"][ids] & (f["obj"][ids] >= 2)
        behind = pos + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (f["dist"][ids] + 2 * 0.33 + 0.45)[:, None]
        pp = torch.where(self.person_on[ids][:, None], behind, self._env.scene.env_origins[ids, :2] + PARK + 20)
        pose = torch.zeros(n, 7, device=dev)
        pose[:, :2], pose[:, 3] = pp, 1.0
        self.person.write_mocap_pose_to_sim(pose, env_ids=ids)

  def _place_in_path(self, ids, ang):
    """Stage >= 2: a support (wall / desk; stage 3 also box / chair) in the direction of the push."""
    n, dev = len(ids), self.device
    self._park(ids)
    on = torch.rand(n, device=dev) < self.cfg.p_object
    choices = [0, 1] if self.cfg.stage == 2 else [0, 1, 2, 3]
    pick = torch.tensor(choices, device=dev)[torch.randint(len(choices), (n,), device=dev)]
    pos = self._robot_xy(ids)
    d = torch.empty(n, device=dev).uniform_(0.35, 1.0)
    for k, name in enumerate(OBJ):
      use = on & (pick == k)
      self.present[ids, k] = use
      c = pos + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (d + HALF[name][0])[:, None]
      c = torch.where(use[:, None], c, self._env.scene.env_origins[ids, :2] + PARK + 3 * k)
      oy = ang + math.pi
      quat = torch.stack([torch.cos(oy / 2), torch.zeros_like(oy), torch.zeros_like(oy), torch.sin(oy / 2)], 1)
      p3 = torch.cat([c, torch.full((n, 1), 0.002, device=dev)], 1)
      if name == "wall":
        self.ents[name].write_mocap_pose_to_sim(torch.cat([p3, quat], 1), env_ids=ids)
      else:
        st = torch.zeros(n, 13, device=dev)
        st[:, :3], st[:, 3:7] = p3, quat
        self.ents[name].write_root_state_to_sim(st, env_ids=ids)
    self._capacity(ids)
    if self.person is not None:
      movable = self.present[ids, 2] | self.present[ids, 3]
      self.person_on[ids] = movable & (torch.rand(n, device=dev) < self.cfg.p_person / 0.5)
      behind = pos + torch.stack([torch.cos(ang), torch.sin(ang)], 1) * (d + 2 * 0.33 + 0.45)[:, None]
      pp = torch.where(self.person_on[ids][:, None], behind, self._env.scene.env_origins[ids, :2] + PARK + 20)
      pose = torch.zeros(n, 7, device=dev)
      pose[:, :2], pose[:, 3] = pp, 1.0
      self.person.write_mocap_pose_to_sim(pose, env_ids=ids)

  def _capacity(self, ids):
    model = self._env.sim.model
    for k, name in enumerate(OBJ):
      if name == "wall":
        cap = torch.full((len(ids),), 1000.0, device=self.device)
      else:
        bid = int(self.ents[name].indexing.body_ids[0])
        bm = model.body_mass
        m = (bm[ids, bid] if bm.dim() == 2 else bm[bid].expand(len(ids))).float()
        cap = torch.minimum(MU[name] * m * 9.81, m * 9.81 * min(HALF[name][0], HALF[name][1]) / min(TOP[name], 0.9))
      self.capacity[ids, k] = cap.clamp(max=1000.0)

  # each step: apply force, integrate the admittance reference, write the compliant command ---------
  def _update_command(self) -> None:
    dt = self._env.step_dt
    self.timer += dt
    start = ((self.timer >= self.t_next) & ((self.timer - self.t_onset) > self.dur + 1.0)).nonzero(as_tuple=False).flatten()
    if len(start):
      self._start(start)
      self.t_next[start] = self.timer[start] + self.dur[start] + torch.empty(len(start), device=self.device).uniform_(2.5, 4.5)
    u = self.timer - self.t_onset
    s = torch.clamp(torch.minimum(u / self.ramp, (self.dur - u) / self.ramp), 0.0, 1.0)
    s = torch.where((u >= 0) & (u < self.dur), s, torch.zeros_like(s))
    self.applied_w = self.force_w * s[:, None]
    zero = torch.zeros_like(self.applied_w)
    parts = [self.applied_w * (self.where == j).float()[:, None] for j in range(3)]
    self.robot.write_external_wrench_to_sim(torch.stack(parts, 1), torch.stack([zero, zero, zero], 1),
                                            body_ids=[self.torso] + self.hands)
    # force signal the policy and the outer loop see
    if self.cfg.force_obs == "estimated":
      self.f_hist = torch.roll(self.f_hist, 1, dims=1)
      self.f_hist[:, 0] = self.applied_w
      lag = 2 + (self.where > 0).long() * 8                     # ~40 ms torso, ~200 ms hands (Phase 1)
      f = self.f_hist[torch.arange(self.num_envs, device=self.device), lag]
      f = f + torch.randn_like(f) * 15.0
      self.f_obs = torch.where((f.norm(dim=1) > 35.0)[:, None], f, torch.zeros_like(f))
    else:
      self.f_obs = self.applied_w
    # admittance reference (horizontal), frozen when supported
    F = self.f_obs[:, :2]
    acc = (F - self.D[:, None] * self.v_ref - self.K[:, None] * self.x_ref) / self.M[:, None]
    self.v_ref = torch.where(self.supported[:, None], torch.zeros_like(self.v_ref), self.v_ref + acc * dt)
    self.v_ref = torch.clamp(self.v_ref, -0.8, 0.8)
    self.x_ref = self.x_ref + self.v_ref * dt
    # braced on a support while the force lasts (+1 s): the task pauses (hold the brace, do not keep
    # walking into the object); it resumes once the force has gone. Without this (C2b) the walker was
    # commanded, and rewarded, to keep walking at v_task while leaning on a desk, and dragged/tipped it.
    self.hold = self.supported & (u >= 0) & (u < self.dur + 1.0)
    v_task = torch.where(self.hold, torch.zeros_like(self.v_task), self.v_task)
    # actual offset from the (paused-while-braced) task path
    qy = yaw_quat(self.robot.data.root_link_quat_w)
    v_w = self.robot.data.root_link_lin_vel_w[:, :2]
    yaw = _yaw(self.robot.data.root_link_quat_w)
    v_task_w = torch.stack([torch.cos(yaw), torch.sin(yaw)], 1) * v_task[:, None]
    self.x_act = self.x_act + (v_w - v_task_w) * dt
    if self.ents:
      self.supported = self.supported | (_object_contact(self._env) & (u >= 0) & (u < self.dur + 1.0))
    # compliant command for the walker (robot yaw frame)
    v_ref_b = quat_apply_inverse(qy, torch.cat([self.v_ref, torch.zeros_like(self.v_ref[:, :1])], 1))[:, :2]
    tw = self._env.command_manager.get_term("twist")
    tw.vel_command_b[:, 0] = v_task + v_ref_b[:, 0]
    tw.vel_command_b[:, 1] = v_ref_b[:, 1]
    tw.vel_command_b[:, 2] = 0.0
    h = self.robot.data.root_link_pos_w[:, 2]
    self.down_time = torch.where(h < 0.45, self.down_time + dt, torch.zeros_like(self.down_time))
    self.metrics["force"] = self.applied_w.norm(dim=1)
    self.metrics["ref_speed"] = self.v_ref.norm(dim=1)

  def _update_metrics(self) -> None:
    pass


def _has(env, name: str) -> bool:
  return name in env.scene.sensors


def _object_contact(env) -> torch.Tensor:
  out = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
  for o in OBJ:
    if _has(env, f"body_{o}"):
      out |= env.scene[f"body_{o}"].data.found.sum(-1) > 0
  return out


def impact_forces(env) -> torch.Tensor:
  """B x n_vulnerable_bodies: contact force from the ground, objects and person (no self-contact)."""
  tot = 0.0
  for src in ("ground",) + OBJ + ("person",):
    if _has(env, f"impact_{src}"):
      tot = tot + env.scene[f"impact_{src}"].data.force.norm(dim=-1)
  return tot


# --------------------------------------------------------------------------------------------- obs

def compliance_obs(env):
  return env.command_manager.get_term("compliance").command


def objects_obs(env):
  from hsafe.train.support import objects_obs as so
  return so(env, term="compliance")


def person_obs(env):
  c = env.command_manager.get_term("compliance")
  r, p = env.scene["robot"], env.scene["person"]
  d = p.data.root_link_pos_w - r.data.root_link_pos_w
  d[:, 2] = 0
  rel = quat_apply_inverse(yaw_quat(r.data.root_link_quat_w), d)[:, :2]
  near = (rel.norm(dim=1) < 3.0) & c.person_on
  return torch.cat([torch.clamp(rel, -3, 3) * near[:, None], near[:, None].float()], 1)


# ----------------------------------------------------------------------------------------- rewards

def alive(env):
  return (env.scene["robot"].data.root_link_pos_w[:, 2] > 0.45).float()


def offset_tracking(env):
  """Actual offset from the task path follows the admittance reference.

  Two kernels: a narrow Gaussian (0.15 m) rewards accurate tracking; a broad exponential
  (OFFSET_BROAD, 0.6 m) keeps a gradient when the robot is far off. With the narrow kernel alone
  (C1), a typical 1 m error earned nothing, so overshooting by 0.7 m after a 20 N s shove
  cost no more than 0.3 m did."""
  c = env.command_manager.get_term("compliance")
  err = (c.x_act - c.x_ref).norm(dim=1)
  active = ((c.timer - c.t_onset) >= 0) & ((c.timer - c.t_onset) < c.dur + 2.0)
  broad = float(os.environ.get("OFFSET_BROAD", "0.6"))
  r = torch.exp(-(err / 0.15) ** 2)
  if broad > 0:
    r = 0.5 * r + 0.5 * torch.exp(-err / broad)
  return r * active.float()


def damage(env):
  """Hard hit (> 400 N) on pelvis or torso from anything, or the torso/head striking the ground
  (> 150 N). A pelvis landing softly on the floor (a controlled sit-down) is not damage."""
  f = impact_forces(env)
  names = list(IMPACT_W)
  idx = [names.index(b) for b in VULNERABLE]
  hit = (f[:, idx] > DAMAGE_N).any(1)
  torso = env.scene["impact_ground"].data.force.norm(dim=-1)[:, names.index("torso_link")] > 150.0
  return (hit | torso).float()


def impact(env):
  f = impact_forces(env)
  w = torch.tensor(list(IMPACT_W.values()), device=env.device)
  return torch.clamp((torch.relu(f - 80.0) / 100.0 * w).sum(1), max=50.0)


def down(env):
  return (env.scene["robot"].data.root_link_pos_w[:, 2] < 0.45).float()


def person_force(env):
  if "person_robot" not in env.scene.sensors:
    return torch.zeros(env.num_envs, device=env.device)
  tot = env.scene["person_robot"].data.force.norm(dim=-1).sum(-1)
  for o in OBJ[2:]:
    tot = tot + env.scene[f"person_{o}"].data.force.norm(dim=-1).sum(-1)
  return torch.clamp(tot / 50.0, max=40.0)


def supported_settle(env):
  """Stage >= 2: once on a support during a push, be still with the load within its capacity."""
  c = env.command_manager.get_term("compliance")
  v = env.scene["robot"].data.root_link_lin_vel_w[:, :2].norm(dim=1)
  ok = torch.ones_like(v, dtype=torch.bool)
  for k, o in enumerate(OBJ):
    f = env.scene[f"body_{o}"].data.force.norm(dim=-1).sum(-1)
    ok &= ~(c.present[:, k] & (f > c.capacity[:, k]))
  return (c.supported & ok).float() * torch.exp(-(v / 0.2) ** 2)


def object_motion(env):
  c = env.command_manager.get_term("compliance")
  tot = torch.zeros(env.num_envs, device=env.device)
  for k, o in enumerate(OBJ[1:], start=1):
    tot += torch.clamp(env.scene[o].data.root_link_lin_vel_w[:, :2].norm(dim=1), max=3.0) * c.present[:, k]
  return tot


def term_damage(env):
  return damage(env) > 0


def term_down_long(env):
  return env.command_manager.get_term("compliance").down_time > 1.5


def person_spec():
  """The person proxy (a mocap capsule) with soft contact. A person is not rigid, and a box or
  caster chair squeezed between the robot and an infinitely stiff, immovable body drives the
  solver to NaN (C3 first attempt: NaN was the main episode end in stage 3, absent in stage 2).
  solref time constant 0.04 s = 8 sim steps (default 0.02 s)."""
  s = _rigid_person_spec()
  g = s.geom("person")
  g.solref = [float(os.environ.get("PERSON_SOLREF", "0.04")), 1.0]
  g.priority = 3                                     # its solref wins over the other geom's
  return s


# ----------------------------------------------------------------------------------------- env cfg

def compliance_env_cfg(play: bool = False):
  from hsafe.train.calm import calm_env_cfg
  stage = int(os.environ.get("COMPLIANCE_STAGE", "1"))
  cfg = calm_env_cfg(play=play)                         # Dex3 (HSAFE_ROBOT) + calm-r3 smoothness (CALM_SCALE)
  cfg.commands.pop("torso_disturbance", None)
  cfg.commands["compliance"] = ComplianceCommandCfg(resampling_time_range=(1e9, 1e9), stage=stage,
                                                    force_obs=os.environ.get("COMPLIANCE_FORCE", "true"))
  from mjlab.entity.entity import EntityCfg as _E
  if stage >= 2:
    for k, name in enumerate(OBJ):
      cfg.scene.entities[name] = EntityCfg(spec_fn=SPECS[name], init_state=_E.InitialStateCfg(pos=(PARK + 3 * k, PARK, 0.002)))
    for name, rng in (("desk", (-0.35, 0.55)), ("box", (-0.7, 0.35)), ("chair", (-0.2, 0.2))):
      cfg.events[f"mass_{name}"] = __import__("mjlab.managers.event_manager", fromlist=["EventTermCfg"]).EventTermCfg(
        func=__import__("mjlab.envs.mdp.dr", fromlist=["pseudo_inertia"]).pseudo_inertia, mode="startup",
        params={"alpha_range": rng, "asset_cfg": SceneEntityCfg(name)})
  if stage >= 3:
    cfg.scene.entities["person"] = EntityCfg(spec_fn=person_spec, init_state=_E.InitialStateCfg(pos=(PARK + 20, PARK, 0.0)))
  sensors = []
  srcs = ("ground",) + (OBJ if stage >= 2 else ()) + (("person",) if stage >= 3 else ())
  for src in srcs:
    sec = (ContactMatch(mode="body", pattern="terrain") if src == "ground" else
           ContactMatch(mode="body", pattern="person", entity="person") if src == "person" else
           ContactMatch(mode="subtree", pattern=src, entity=src))
    sensors.append(ContactSensorCfg(name=f"impact_{src}", primary=ContactMatch(mode="body", pattern=tuple(IMPACT_W), entity="robot"),
                                    secondary=sec, fields=("found", "force"), reduce="netforce", num_slots=1))
  if stage >= 2:
    for o in OBJ:                                       # any robot body on each object (support contact)
      sensors.append(ContactSensorCfg(name=f"body_{o}", primary=ContactMatch(mode="subtree", pattern="pelvis", entity="robot"),
                                      secondary=ContactMatch(mode="subtree", pattern=o, entity=o), fields=("found", "force"),
                                      reduce="netforce", num_slots=1))
  if stage >= 3:
    sensors.append(ContactSensorCfg(name="person_robot", primary=ContactMatch(mode="subtree", pattern="pelvis", entity="robot"),
                                    secondary=ContactMatch(mode="body", pattern="person", entity="person"), fields=("found", "force"),
                                    reduce="netforce", num_slots=1))
    for o in OBJ[2:]:
      sensors.append(ContactSensorCfg(name=f"person_{o}", primary=ContactMatch(mode="subtree", pattern=o, entity=o),
                                      secondary=ContactMatch(mode="body", pattern="person", entity="person"), fields=("found", "force"),
                                      reduce="netforce", num_slots=1))
  cfg.scene.sensors = (cfg.scene.sensors or ()) + tuple(sensors)
  # actions: walker joints + per-limb stiffness
  import dataclasses
  old = cfg.actions["joint_pos"]
  kw = {f.name: getattr(old, f.name) for f in dataclasses.fields(old) if f.init and hasattr(old, f.name)}
  kw.pop("alpha", None)
  cfg.actions["joint_pos"] = StiffJointPositionActionCfg(**kw)
  cfg.actions["stiffness"] = LimbStiffnessActionCfg()
  # observations (appended)
  for g in ("actor", "critic"):
    t = cfg.observations[g].terms
    t["compliance"] = ObservationTermCfg(func=compliance_obs)
    if stage >= 2:
      t["objects"] = ObservationTermCfg(func=objects_obs)
    if stage >= 3:
      t["person"] = ObservationTermCfg(func=person_obs)
  # terminations: damage ends the episode; a soft fall ends it only after 1.5 s down
  cfg.terminations.pop("fell_over", None)
  cfg.terminations["damage"] = TerminationTermCfg(func=term_damage, time_out=False)
  cfg.terminations["down_long"] = TerminationTermCfg(func=term_down_long, time_out=False)
  from mjlab.envs.mdp.terminations import nan_detection
  cfg.terminations["nan"] = TerminationTermCfg(func=nan_detection, time_out=False)
  cfg.rewards.pop("is_terminated", None)
  w = lambda k, d: float(os.environ.get(k, d))
  # 1. people
  if stage >= 3:
    cfg.rewards["person"] = RewardTermCfg(func=person_force, weight=-w("W_PERSON", "20.0"))
  # 2. robot
  cfg.rewards["damage"] = RewardTermCfg(func=damage, weight=-w("W_DAMAGE", "500.0"))
  cfg.rewards["impact"] = RewardTermCfg(func=impact, weight=-w("W_IMPACT", "2.0"))
  cfg.rewards["down"] = RewardTermCfg(func=down, weight=-w("W_DOWN", "3.0"))
  if stage >= 2:
    cfg.rewards["object_motion"] = RewardTermCfg(func=object_motion, weight=-w("W_OBJMOTION", "2.0"))
    cfg.rewards["supported_settle"] = RewardTermCfg(func=supported_settle, weight=w("W_SETTLE", "1.0"))
  # 3. task and compliance (the inherited velocity tracking now tracks the compliant command)
  cfg.rewards["offset_tracking"] = RewardTermCfg(func=offset_tracking, weight=w("W_OFFSET", "1.0"))
  cfg.rewards["alive"] = RewardTermCfg(func=alive, weight=w("W_ALIVE", "2.0"))
  cfg.sim.njmax = max(int(cfg.sim.njmax or 0), 4000)
  cfg.sim.nconmax = max(int(cfg.sim.nconmax or 0), 800)
  for g in ("actor", "critic"):
    for t in cfg.observations[g].terms.values():
      if inspect.isfunction(t.func):
        t.func = _finite(t.func, 100.0)
  for t in cfg.rewards.values():
    if inspect.isfunction(t.func):
      t.func = _finite(t.func, 1e3)
  return cfg


def register() -> None:
  from mjlab.tasks.registry import register_mjlab_task

  from humanoid_carry_mjlab.rl.runner import BimanualReachOnPolicyRunner
  from humanoid_carry_mjlab.rl_cfg import humanoid_bimanual_reach_ppo_runner_cfg

  register_mjlab_task(task_id="Humanoid-Compliance-Flat-Unitree-G1", env_cfg=compliance_env_cfg(),
                      play_env_cfg=compliance_env_cfg(play=True), rl_cfg=humanoid_bimanual_reach_ppo_runner_cfg(),
                      runner_cls=BimanualReachOnPolicyRunner)
