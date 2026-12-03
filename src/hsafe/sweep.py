"""Baseline disturbance sweeps (milestone 3): grids, per-condition runners and exact trial replay."""

from __future__ import annotations

import mujoco
import numpy as np

from hsafe.gait import phase_at, support_label, touchdowns
from hsafe.sim import FrictionPatch, G1Sim, Push
from hsafe.walker import OnnxWalker

STRIDE = 0.48          # s, measured in milestone 1 (constant across 0.3-1.0 m/s)
N_ONSET = 12           # onsets spaced 0.04 s = one stride
HORIZON = 4.0          # s after disturbance onset
PUSH_DUR = 0.1         # s
LOADED_N = 100.0       # N, ~30% body weight: a foot above this is load-bearing

PUSH_GRID = {
  "speed": (0.0, 0.6),
  "point": ("pelvis", "chest"),
  "dir_deg": (0, 45, 90, 135, 180, 225, 270, 315),     # body frame: 0 forward, 90 left
  "impulse": (5, 10, 15, 20, 25, 30, 40, 50, 60),       # N s (training kicks reach ~17 N s)
}
POINTS = {"pelvis": ("pelvis", (0.0, 0.0, 0.0)), "chest": ("torso_link", (0.0, 0.0, 0.25))}
SLIP_GRID = {
  "speed": (0.3, 0.6, 1.0),
  "mu": (0.02, 0.05, 0.1, 0.2, 0.4, 1.0),
  "ahead": tuple(np.round(0.25 + 0.04 * np.arange(N_ONSET), 2)),   # patch start ahead of pelvis, m
}
PATCH = (0.6, 1.2)     # m, length along route x width


# ----------------------------------------------------------------------------------------------
def _warm(sim: G1Sim, speed: float) -> list[dict]:
  sim.reset()
  sim.run(1.5)
  sim.command((speed, 0.0, 0.0))
  sim.run(3.0)
  return list(sim.log)


def _yaw(sim: G1Sim) -> float:
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  return float(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))


def _onsets(sim: G1Sim, speed: float, n: int):
  """Yield (k, snapshot, onset_info, reference_log) for n onsets across one stride."""
  warm = _warm(sim, speed)
  base = sim.snapshot()
  for k in range(n):
    sim.restore(base)
    for _ in range(2 * k):
      sim.step()
    pre = warm + list(sim.log)
    info = {"onset_k": k, "support": support_label(pre[-1]["feet"]),
            "phase": phase_at(pre, sim.t) if speed > 0 else float("nan")}
    snap = sim.snapshot()
    sim.run(HORIZON, stop_on_fall=False)
    ref = list(sim.log)
    yield k, snap, info, ref


def _measure(sim: G1Sim, ref: list[dict], t0: float, fall: str | None) -> dict:
  log = sim.log
  n = len(log)
  pos = np.array([r["pos"][:2] for r in log])
  rpos = np.array([r["pos"][:2] for r in ref[:n]])
  dev = np.linalg.norm(pos - rpos, axis=1)
  win = [r for r in log if r["t"] - t0 <= 2.0]
  steps = len(touchdowns(win, 0)) + len(touchdowns(win, 1))
  rsteps = len(touchdowns([r for r in ref if r["t"] - t0 <= 2.0], 0)) + \
      len(touchdowns([r for r in ref if r["t"] - t0 <= 2.0], 1))
  # slip = horizontal speed of a foot carrying > LOADED_N normal force (excludes touchdown/toe-off)
  # and has been for 3 ticks (60 ms), which excludes the touchdown impact tick
  loaded_slip = []
  for i in range(2, n):
    for j in (0, 1):
      if all(log[i - q]["foot_fn"][j] > LOADED_N for q in range(3)):
        loaded_slip.append(log[i]["foot_speed"][j])
  early = [r for r in log if r["t"] - t0 <= PUSH_DUR + 0.5]
  return {
    "fell": fall is not None, "fall_reason": fall or "",
    "t_fall": (log[-1]["t"] - t0) if fall else float("nan"),
    "max_tilt": max(r["tilt"] for r in log), "min_height": min(r["height"] for r in log),
    "steps_2s": steps, "extra_steps_2s": steps - rsteps,
    "dev_final": float(dev[-1]), "dev_max": float(dev.max()),
    "max_loaded_foot_slip": float(max(loaded_slip)) if loaded_slip else float("nan"),
    "sat_frac_early": float(np.mean([r["sat_any"] for r in early])),
  }


# ----------------------------------------------------------------------------------------------
def push_trial(sim: G1Sim, snap, ref, speed, point, dir_deg, impulse) -> dict:
  sim.restore(snap)
  t0 = sim.t
  body, off = POINTS[point]
  th = _yaw(sim) + np.radians(dir_deg)
  F = impulse / PUSH_DUR
  sim.pushes.append(Push(t0, PUSH_DUR, (F * np.cos(th), F * np.sin(th), 0.0), body, off))
  fall = sim.run(HORIZON)
  return _measure(sim, ref, t0, fall)


def run_push_condition(walker: OnnxWalker, speed: float, point: str, dir_deg: int,
                       quick: bool = False) -> list[dict]:
  sim = G1Sim(walker)
  rows = []
  imps = PUSH_GRID["impulse"][::4] if quick else PUSH_GRID["impulse"]
  for k, snap, info, ref in _onsets(sim, speed, 3 if quick else N_ONSET):
    base = {"kind": "push", "speed": speed, "point": point, "dir_deg": dir_deg, **info}
    ref_fall = any(sim.fallen(r) for r in ref)
    rows.append({**base, "impulse": 0, "fell": ref_fall, "fall_reason": "ref" if ref_fall else ""})
    for imp in imps:
      rows.append({**base, "impulse": imp, **push_trial(sim, snap, ref, speed, point, dir_deg, imp)})
  return rows


def _patch_sim(walker: OnnxWalker) -> tuple[G1Sim, int]:
  sim = G1Sim(walker, scene_edit=FrictionPatch(center=(-50.0, 0.0), size=PATCH).add_to)
  gid = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "slip_patch")
  foot_pri = max(sim.m.geom_priority[g] for g in range(sim.m.ngeom)
                 if sim.m.geom_bodyid[g] in sim.foot_ids)
  assert sim.m.geom_priority[gid] > foot_pri, "patch friction would not override the foot's"
  return sim, gid


def slip_trial(sim: G1Sim, gid: int, snap, ref, mu: float, ahead: float) -> dict:
  sim.restore(snap)
  t0 = sim.t
  x, y = sim.d.qpos[sim.io.root_q:sim.io.root_q + 2]
  place_patch(sim, gid, x + ahead + PATCH[0] / 2, y, mu)
  fall = sim.run(HORIZON)
  out = _measure(sim, ref, t0, fall)
  out["patch_contact_ticks"] = sum(r.get("on_patch", False) for r in sim.log)
  place_patch(sim, gid, -50.0, 0.0, mu)
  return out


def place_patch(sim: G1Sim, gid: int, x: float, y: float, mu: float) -> None:
  mid = sim.m.body_mocapid[sim.m.geom_bodyid[gid]]
  sim.d.mocap_pos[mid, :2] = [x, y]
  sim.m.geom_friction[gid, 0] = mu
  mujoco.mj_forward(sim.m, sim.d)


def run_slip_condition(walker: OnnxWalker, speed: float, mu: float, quick: bool = False) -> list[dict]:
  sim, gid = _patch_sim(walker)
  _warm(sim, speed)
  snap = sim.snapshot()
  sim.restore(snap)      # clears the warm-up log so `ref` starts at the trial onset
  sim.run(HORIZON, stop_on_fall=False)
  ref = list(sim.log)
  aheads = SLIP_GRID["ahead"][::4] if quick else SLIP_GRID["ahead"]
  rows = []
  for a in aheads:
    rows.append({"kind": "slip", "speed": speed, "mu": mu, "ahead": float(a),
                 **slip_trial(sim, gid, snap, ref, mu, float(a))})
  return rows


# ----------------------------------------------------------------------------------------------
def replay_trial(row: dict, walker: OnnxWalker | None = None) -> G1Sim:
  """Regenerate one sweep row exactly (deterministic), returning the sim with its log/qpos trace.

  The returned sim has attribute `qpos_trace` (ticks x nq) for rendering.
  """
  walker = walker or OnnxWalker()
  trace: list[np.ndarray] = []
  if row["kind"] == "push":
    sim = G1Sim(walker)
    for k, snap, info, ref in _onsets(sim, float(row["speed"]), N_ONSET):
      if k == int(float(row["onset_k"])):
        break
    sim.restore(snap)
    imp = float(row["impulse"])
    if imp > 0:
      body, off = POINTS[row["point"]]
      th = _yaw(sim) + np.radians(float(row["dir_deg"]))
      F = imp / PUSH_DUR
      sim.pushes.append(Push(sim.t, PUSH_DUR, (F * np.cos(th), F * np.sin(th), 0.0), body, off))
  else:
    sim, gid = _patch_sim(walker)
    _warm(sim, float(row["speed"]))
    x, y = sim.d.qpos[sim.io.root_q:sim.io.root_q + 2]
    place_patch(sim, gid, x + float(row["ahead"]) + PATCH[0] / 2, y, float(row["mu"]))
  sim.log = []
  for _ in range(int(round((HORIZON + 1.0) / sim.ctrl_dt))):
    rec = sim.step()
    trace.append(sim.d.qpos.copy())
    if sim.fallen(rec) and len(trace) > 0:
      # keep filming 1 s past the fall so the outcome is visible
      for _ in range(int(1.0 / sim.ctrl_dt)):
        sim.step()
        trace.append(sim.d.qpos.copy())
      break
  sim.qpos_trace = np.array(trace)
  return sim
