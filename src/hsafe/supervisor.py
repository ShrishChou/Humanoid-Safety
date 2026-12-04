"""Learned recovery supervisor over an unchanged walker (walker B, deployable version).

At decision time (a fixed latency after a disturbance is detected) the supervisor sees only what a
deployed robot could: proprioception (pelvis velocity, angular velocity, gravity direction, height,
foot positions and contacts, the command being executed) and the position of the nearest person
relative to the pelvis. It does not see the push. For each candidate command it predicts the
outcome (fall, peak contact force on the person, contact yes/no) and issues the least risky one;
it keeps the nominal command unless the predicted gain exceeds a margin (limits needless
interventions).

The candidate set is E1's: the twist commands relative to the push side, plus hand variants. The
push side is estimated from the lateral pelvis velocity at decision time.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import torch
from torch import nn

from hsafe.redirect import command_set, person_contact
from hsafe.sim import G1Sim

CMD_NAMES = ("nominal", "stop", "slow", "lean_into_push", "go_with_push", "turn_away", "back_off",
             "hands_tuck", "hands_toward_push", "stop_hands_tuck")
DECISION_TICKS = 5            # 100 ms after onset at 50 Hz
N_FEAT = 26
CMD_YZ = (17, 18)             # commanded lateral / yaw rate: always 0 in training data, ignored at inference
Z_CLIP = 6.0                  # standardized features are clipped to +-6 (guards against out-of-range inputs)


def heading(sim: G1Sim) -> tuple[float, np.ndarray, np.ndarray]:
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
  c, s = np.cos(yaw), np.sin(yaw)
  return yaw, np.array([[c, -s], [s, c]]), sim.d.qpos[sim.io.root_q:sim.io.root_q + 2].copy()


def features(sim: G1Sim, speed: float, person_xy) -> tuple[np.ndarray, int]:
  """Decision-time features (deployable quantities only) and the estimated push side (+1 left)."""
  d, io = sim.d, sim.io
  _, R, p = heading(sim)
  v_w = d.qvel[io.root_v:io.root_v + 3]
  v_h = np.r_[R.T @ v_w[:2], v_w[2]]
  w_b = d.qvel[io.root_v + 3:io.root_v + 6]
  g = sim.io.projected_gravity(d)
  h = d.qpos[io.root_q + 2]
  feet = [R.T @ (d.xpos[b][:2] - p) for b in sim.foot_ids]
  rec = sim.log[-1] if sim.log else None
  fc = [float(x) for x in rec["feet"]] if rec else [1.0, 1.0]
  side = 1 if v_h[1] >= 0 else -1
  if person_xy is None:
    pr = np.zeros(3)
  else:
    rel = R.T @ (np.asarray(person_xy) - p)
    pr = np.array([*np.clip(rel, -3, 3), 1.0])
  f = np.r_[v_h, w_b, g, h, feet[0], feet[1], fc, sim.exec.twist, speed, pr, side * pr[1], side,
            np.linalg.norm(v_h[:2])]
  assert f.size == N_FEAT, f.size
  return f.astype(np.float32), side


def candidates(speed: float, side: int) -> dict[str, tuple]:
  c = command_set(speed, side, hands=True)
  return {n: c[n] for n in CMD_NAMES}


def rollout(sim: G1Sim, snap, cmd, horizon_ticks: int, person_gid: int) -> dict:
  """Continue from a decision-time snapshot under `cmd`; outcome over the remaining horizon."""
  sim.restore(snap)
  if len(cmd) == 2:
    sim.command(cmd[0])
    sim.exec.hands = np.asarray(cmd[1], float)
  else:
    sim.command(cmd)
  _, R, p0 = heading(sim)
  peak, fell = 0.0, None
  for _ in range(horizon_ticks):
    rec = sim.step()
    peak = max(peak, _contact_force(sim, person_gid))
    fell = fell or sim.fallen(rec)
    if fell:
      break
  lat = float((R.T @ (sim.d.qpos[sim.io.root_q:sim.io.root_q + 2] - p0))[1])
  return {"fell": fell is not None, "peak_N": peak, "contact": peak > 1.0, "final_lateral": lat}


def _contact_force(sim: G1Sim, gid: int) -> float:
  if gid < 0:
    return 0.0
  sim._person_gid = gid
  return person_contact(sim)


# ------------------------------------------------------------------------------------------- model

class OutcomeNet(nn.Module):
  """(features, command one-hot) -> [fall logit, log1p(peak N), contact logit]."""

  def __init__(self, n_feat: int = N_FEAT, n_cmd: int = len(CMD_NAMES), hidden: int = 256):
    super().__init__()
    self.register_buffer("mu", torch.zeros(n_feat))
    self.register_buffer("sd", torch.ones(n_feat))
    self.net = nn.Sequential(nn.Linear(n_feat + n_cmd, hidden), nn.ELU(), nn.Linear(hidden, hidden), nn.ELU(),
                             nn.Linear(hidden, hidden), nn.ELU(), nn.Linear(hidden, 3))

  def forward(self, f: torch.Tensor, c: torch.Tensor) -> torch.Tensor:
    z = torch.clamp((f - self.mu) / self.sd, -Z_CLIP, Z_CLIP)
    return self.net(torch.cat([z, c], -1))


@dataclass
class Supervisor:
  """Ensemble of outcome nets. A command replaces the nominal one only if the ensemble's predicted
  risk reduction, minus `caution` x its spread across members, exceeds `margin_N`."""
  nets: list
  margin_N: float = 50.0          # switch from nominal only if predicted risk drops by more than this
  fall_cost_N: float = 2000.0     # a fall counts like a 2 kN contact
  caution: float = 1.0

  @classmethod
  def load(cls, path: Path, **kw) -> "Supervisor":
    path = Path(path)
    files = sorted(path.glob("outcome_net*.pt")) if path.is_dir() else [path]
    nets = []
    for f in files:
      net = OutcomeNet()
      net.load_state_dict(torch.load(f, map_location="cpu"))
      net.eval()
      nets.append(net)
    return cls(nets, **kw)

  def _risk(self, net, f: np.ndarray) -> np.ndarray:
    f = np.array(f, np.float32)
    f[list(CMD_YZ)] = 0.0
    with torch.no_grad():
      F = torch.as_tensor(f)[None].repeat(len(CMD_NAMES), 1)
      out = net(F, torch.eye(len(CMD_NAMES)))
    p_fall = torch.sigmoid(out[:, 0]).numpy()
    peak = np.expm1(out[:, 1].clamp(min=0).numpy())
    p_con = torch.sigmoid(out[:, 2]).numpy()
    return p_fall * self.fall_cost_N + p_con * peak

  def risks(self, f: np.ndarray) -> np.ndarray:
    return np.mean([self._risk(n, f) for n in self.nets], 0)

  def choose(self, f: np.ndarray) -> str:
    R = np.array([self._risk(n, f) for n in self.nets])          # members x commands
    gain = R[:, :1] - R                                           # improvement over nominal
    score = gain.mean(0) - (self.caution * gain.std(0) if len(self.nets) > 1 else 0.0)
    k = int(np.argmax(score))
    return CMD_NAMES[k] if k != 0 and score[k] > self.margin_N else "nominal"


def person_geom(sim: G1Sim) -> int:
  return mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "person")
