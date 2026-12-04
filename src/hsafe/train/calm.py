"""Calm walker: the torso-load walker fine-tuned to recover with controlled, not violent, motion.

J1 showed that filtering a trained walker's joint targets after the fact makes recovery worse (it
was trained to act on undelayed targets) and even more violent. The training penalties that keep
motion smooth are tiny next to the fall penalty (action rate -0.05, joint acc -2.5e-7 vs
termination -200), so the policy learned to "save" falls with fast, large motions. This fine-tune
raises the smoothness terms and, optionally, trains with the target low-pass filter in the loop so
the policy learns to act through it.

  CALM_SCALE   multiplies action_rate_l2 (x10 by default), joint_acc_l2, body_ang_vel and
               angular_momentum (x4 by default, i.e. CALM_SCALE * 0.4)
  CALM_ALPHA   if < 1, joint targets are low-passed at the policy rate:
               q = alpha * q_new + (1 - alpha) * q_prev   (deploy with the same filter, observe raw)
"""

from __future__ import annotations

import dataclasses
import os

import torch
from mjlab.envs.mdp.actions.actions import JointPositionAction, JointPositionActionCfg

from humanoid_carry_mjlab.env_cfg_stage1 import unitree_g1_bimanual_reach_flat_env_cfg


@dataclasses.dataclass(kw_only=True)
class FilteredJointPositionActionCfg(JointPositionActionCfg):
  alpha: float = 0.6

  def build(self, env):
    return FilteredJointPositionAction(self, env)


class FilteredJointPositionAction(JointPositionAction):
  """Joint position targets low-passed once per policy step (the harness's ActionFilter, alpha)."""

  def __init__(self, cfg: FilteredJointPositionActionCfg, env):
    super().__init__(cfg=cfg, env=env)
    self._prev: torch.Tensor | None = None

  def process_actions(self, actions: torch.Tensor):
    super().process_actions(actions)
    new = self._processed_actions
    if self._prev is None:                       # start from the default pose (what reset holds)
      off = self._offset if isinstance(self._offset, torch.Tensor) else torch.full_like(new, self._offset)
      self._prev = off.clone().expand_as(new).clone()
    self._processed_actions = self.cfg.alpha * new + (1.0 - self.cfg.alpha) * self._prev
    self._prev = self._processed_actions.clone()

  def reset(self, env_ids=None) -> None:
    super().reset(env_ids)
    if self._prev is not None:
      off = self._offset if isinstance(self._offset, torch.Tensor) else torch.full_like(self._prev, self._offset)
      if env_ids is None:
        self._prev[:] = off
      else:
        self._prev[env_ids] = off[env_ids]


def calm_env_cfg(play: bool = False):
  cfg = unitree_g1_bimanual_reach_flat_env_cfg(play=play)
  from hsafe.robots.g1_dex3 import maybe_use_dex3
  maybe_use_dex3(cfg)
  s = float(os.environ.get("CALM_SCALE", "10"))
  cfg.rewards["action_rate_l2"].weight *= s
  for k in ("joint_acc_l2", "body_ang_vel", "angular_momentum"):
    cfg.rewards[k].weight *= 0.4 * s
  alpha = float(os.environ.get("CALM_ALPHA", "1.0"))
  if alpha < 1.0:
    old = cfg.actions["joint_pos"]
    kw = {f.name: getattr(old, f.name) for f in dataclasses.fields(old) if f.init}
    cfg.actions["joint_pos"] = FilteredJointPositionActionCfg(**kw, alpha=alpha)
  return cfg


def register() -> None:
  from mjlab.tasks.registry import register_mjlab_task

  from humanoid_carry_mjlab.rl.runner import BimanualReachOnPolicyRunner
  from humanoid_carry_mjlab.rl_cfg import humanoid_bimanual_reach_ppo_runner_cfg

  register_mjlab_task(
    task_id="Humanoid-Calm-Flat-Unitree-G1",
    env_cfg=calm_env_cfg(),
    play_env_cfg=calm_env_cfg(play=True),
    rl_cfg=humanoid_bimanual_reach_ppo_runner_cfg(),
    runner_cls=BimanualReachOnPolicyRunner,
  )
