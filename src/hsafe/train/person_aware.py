"""Walker A: the torso-load walker fine-tuned to recover from pushes without hitting a nearby person.

E1/E2 showed the command interface cannot steer the torso-load walker's recovery away from a person
(best command sequences avoid contact in 6-7 of 17-43 states at 100 ms latency), so this extends the
motor policy itself. Everything from the G1-Force-Movement torso-load recipe is kept (walking,
hand reach, torso wrench DR, random pushes); added:

  person entity     kinematic capsule (r 0.2 m, h 1.7 m, the harness proxy), one per env
  person event      every 2-4 s: place the person beside the robot's path (lateral 0.45-1.5 m on a
                    random side, 0-1.2 m ahead of the pelvis along its heading), or park it away
                    (25 %); with prob. 0.7 kick the pelvis toward the person (lateral dv 0.2-0.9 m/s,
                    ~7-32 N s for the G1, the E1 range)
  observation       person_rel = (dx, dy) of the person in the pelvis yaw frame (clipped to 3 m) and
                    a present flag; appended last, so the torso-load checkpoint loads with zero-
                    initialised new input weights (G1-Force-Movement's obs-growth loader)
  rewards           person_contact: -w_c (found + |F| / 200 N, capped at 10) per step
                    person_clearance: -w_k relu(0.35 - pelvis surface distance) / 0.35
                    (w_c, w_k from PA_CONTACT_W / PA_CLEAR_W, default 1)

Runs in the G1-Force-Movement venv via scripts/train_hsafe.py.
"""

from __future__ import annotations

import math
import os

import mujoco
import torch
from mjlab.entity import EntityCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.utils.lab_api.math import quat_apply_inverse, yaw_quat

from humanoid_carry_mjlab.env_cfg_stage1 import unitree_g1_bimanual_reach_flat_env_cfg

PERSON_R, PERSON_H = 0.20, 1.70
PARK = 50.0          # m: where an absent person waits (far outside any interaction)


def person_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = s.worldbody.add_body(name="person", mocap=True)
  g = b.add_geom(name="person", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                 size=[PERSON_R, (PERSON_H - 2 * PERSON_R) / 2, 0], pos=[0, 0, PERSON_H / 2],
                 rgba=[0.95, 0.55, 0.25, 1])
  del g
  return s


# --------------------------------------------------------------------------------------------- events

def place_person_and_push(env, env_ids, lateral=(0.45, 1.5), ahead=(0.0, 1.2), p_absent=0.25,
                          p_push=0.7, dv=(0.2, 0.9)) -> None:
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device)
  n = len(env_ids)
  robot, person = env.scene["robot"], env.scene["person"]
  pos = robot.data.root_link_pos_w[env_ids]
  q = robot.data.root_link_quat_w[env_ids]
  w, x, y, z = q.unbind(-1)
  yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  fwd = torch.stack([torch.cos(yaw), torch.sin(yaw)], -1)
  left = torch.stack([-torch.sin(yaw), torch.cos(yaw)], -1)
  side = torch.where(torch.rand(n, device=env.device) < 0.5, -1.0, 1.0)
  L = torch.empty(n, device=env.device).uniform_(*lateral)
  a = torch.empty(n, device=env.device).uniform_(*ahead)
  xy = pos[:, :2] + fwd * a[:, None] + left * (side * L)[:, None]
  absent = torch.rand(n, device=env.device) < p_absent
  xy = torch.where(absent[:, None], pos[:, :2] + PARK, xy)
  pose = torch.zeros(n, 7, device=env.device)
  pose[:, :2] = xy
  pose[:, 3] = 1.0
  person.write_mocap_pose_to_sim(pose, env_ids=env_ids)
  env.extras.setdefault("person_present", torch.zeros(env.num_envs, device=env.device))
  env.extras["person_present"][env_ids] = (~absent).float()
  # lateral kick toward the person
  push = (torch.rand(n, device=env.device) < p_push) & ~absent
  if push.any():
    ids = env_ids[push]
    v = robot.data.root_link_vel_w[ids].clone()
    mag = torch.empty(len(ids), device=env.device).uniform_(*dv)
    v[:, :2] += left[push] * (side[push] * mag)[:, None]
    robot.write_root_link_velocity_to_sim(v, env_ids=ids)


def park_person(env, env_ids) -> None:
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device)
  pose = torch.zeros(len(env_ids), 7, device=env.device)
  pose[:, :2] = env.scene["robot"].data.root_link_pos_w[env_ids, :2] + PARK
  pose[:, 3] = 1.0
  env.scene["person"].write_mocap_pose_to_sim(pose, env_ids=env_ids)
  env.extras.setdefault("person_present", torch.zeros(env.num_envs, device=env.device))
  env.extras["person_present"][env_ids] = 0.0


# ---------------------------------------------------------------------------------------- observation

def _rel(env) -> torch.Tensor:
  robot, person = env.scene["robot"], env.scene["person"]
  d = person.data.root_link_pos_w - robot.data.root_link_pos_w
  d[:, 2] = 0.0
  return quat_apply_inverse(yaw_quat(robot.data.root_link_quat_w), d)[:, :2]


def person_rel(env) -> torch.Tensor:
  present = env.extras.get("person_present", torch.zeros(env.num_envs, device=env.device))
  rel = torch.clamp(_rel(env), -3.0, 3.0) * present[:, None]
  return torch.cat([rel, present[:, None]], -1)


# -------------------------------------------------------------------------------------------- rewards

def person_contact(env, sensor_name: str = "person_contact") -> torch.Tensor:
  data = env.scene[sensor_name].data
  found = (data.found > 0).any(-1).float()
  f = torch.linalg.norm(data.force, dim=-1).sum(-1)
  return found + torch.clamp(f / 200.0, max=10.0)


def person_clearance(env, margin: float = 0.35) -> torch.Tensor:
  present = env.extras.get("person_present", torch.zeros(env.num_envs, device=env.device))
  surf = torch.linalg.norm(_rel(env), dim=-1) - PERSON_R
  return torch.relu(margin - surf) / margin * present


# ------------------------------------------------------------------------------------------ env cfg

def person_aware_env_cfg(play: bool = False):
  cfg = unitree_g1_bimanual_reach_flat_env_cfg(play=play)
  from hsafe.robots.g1_dex3 import maybe_use_dex3
  maybe_use_dex3(cfg)
  cfg.scene.entities["person"] = EntityCfg(spec_fn=person_spec)
  cfg.scene.sensors = (cfg.scene.sensors or ()) + (ContactSensorCfg(
    name="person_contact",
    primary=ContactMatch(mode="subtree", pattern="pelvis", entity="robot"),
    secondary=ContactMatch(mode="body", pattern="person", entity="person"),
    fields=("found", "force"), reduce="netforce", num_slots=1),)
  cfg.events["park_person"] = EventTermCfg(func=park_person, mode="reset")
  cfg.events["person"] = EventTermCfg(func=place_person_and_push, mode="interval", interval_range_s=(2.0, 4.0))
  for group in ("actor", "critic"):
    cfg.observations[group].terms["person_rel"] = ObservationTermCfg(func=person_rel)
  cfg.rewards["person_contact"] = RewardTermCfg(func=person_contact,
                                                weight=-float(os.environ.get("PA_CONTACT_W", "1.0")))
  cfg.rewards["person_clearance"] = RewardTermCfg(func=person_clearance,
                                                  weight=-float(os.environ.get("PA_CLEAR_W", "1.0")))
  return cfg


def register() -> None:
  from mjlab.tasks.registry import register_mjlab_task

  from humanoid_carry_mjlab.rl.runner import BimanualReachOnPolicyRunner
  from humanoid_carry_mjlab.rl_cfg import humanoid_bimanual_reach_ppo_runner_cfg

  register_mjlab_task(
    task_id="Humanoid-PersonAware-Flat-Unitree-G1",
    env_cfg=person_aware_env_cfg(),
    play_env_cfg=person_aware_env_cfg(play=True),
    rl_cfg=humanoid_bimanual_reach_ppo_runner_cfg(),   # same experiment dir: resumes torso-load runs
    runner_cls=BimanualReachOnPolicyRunner,
  )


del math
