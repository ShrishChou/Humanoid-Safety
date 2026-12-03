"""Gait-phase labels from foot contacts (the mjlab walker has no phase clock in its observation)."""

from __future__ import annotations

import numpy as np


def support_label(feet) -> str:
  l, r = feet
  return {(True, True): "DS", (True, False): "LS", (False, True): "RS", (False, False): "FL"}[(l, r)]


def touchdowns(log: list[dict], foot: int, min_air: float = 0.07) -> list[float]:
  """Touchdown times, ignoring contact flicker: the foot must have been airborne >= min_air."""
  out, t_off = [], None
  prev = None
  for rec in log:
    c = rec["feet"][foot]
    if prev and not c:
      t_off = rec["t"]
    elif prev is False and c and t_off is not None and rec["t"] - t_off >= min_air - 1e-9:
      out.append(rec["t"])
    prev = c
  return out


def gait_stats(log: list[dict]) -> dict:
  """Stride period, duty factor and double-support fraction over a steady-state window."""
  td = touchdowns(log, 0)
  period = float(np.median(np.diff(td))) if len(td) >= 3 else float("nan")
  feet = np.array([r["feet"] for r in log], bool)
  return {
    "stride_period": period,
    "duty_L": float(feet[:, 0].mean()), "duty_R": float(feet[:, 1].mean()),
    "double_support": float((feet[:, 0] & feet[:, 1]).mean()),
    "flight": float((~feet[:, 0] & ~feet[:, 1]).mean()),
  }


def phase_at(log: list[dict], t: float) -> float:
  """Continuous phase in [0,1): time since last left touchdown / local stride period."""
  td = [x for x in touchdowns(log, 0) if x <= t + 1e-9]
  if len(td) < 2:
    return float("nan")
  per = td[-1] - td[-2]
  return float(((t - td[-1]) / per) % 1.0)
