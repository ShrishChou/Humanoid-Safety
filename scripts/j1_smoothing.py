"""J1: does constraining the walker's motion (inference-time target filtering) make recovery calmer
without making it worse?

Variants filter the torso-load walker's joint targets (hsafe.sim.ActionFilter): exponential low-pass
(alpha) and/or a joint-target rate limit (rad/s). For each variant:
  walk     6 s at 0.6 m/s, no push: falls, speed, smoothness
  push     the 48 E1 states (lateral chest push 15-30 N s, 6 gait phases), person absent and at 0.8 m:
           falls, peak person force, smoothness over the 1.5 s after onset
  hallway  house_hallway seeds 0-2, S2 pushes (20/30 N s): falls, robot-furniture contact, supported
           recoveries (touched furniture and stayed up)
Smoothness: RMS joint-target rate (rad/s), peak joint speed (rad/s), peak pelvis angular velocity
(rad/s), peak foot height (m, leg flinging).

    uv run python scripts/j1_smoothing.py --walker <onnx> --variant 0 --out results/4_smooth_motion/filters_and_calm_walkers
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s2_scenes import WALK_TIMES, Watch, route_cmd, walk  # noqa: E402

from hsafe.redirect import PersonProxy, _heading_frame, place_person, person_contact  # noqa: E402
from hsafe.scenes import make_scene  # noqa: E402
from hsafe.sim import ActionFilter, G1Sim, Push  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402

VARIANTS = [
  ("off", 1.0, None),
  ("ema0.6", 0.6, None),
  ("ema0.4", 0.4, None),
  ("ema0.25", 0.25, None),
  ("rate8", 1.0, 8.0),
  ("rate5", 1.0, 5.0),
  ("rate3", 1.0, 3.0),
  ("ema0.5+rate5", 0.5, 5.0),
]
SPEED = 0.6


def smooth_metrics(sim: G1Sim, n: int, person_gid: int | None = None, stop_on_fall: bool = True,
                   route: bool = False) -> dict:
  io = sim.io
  qt_prev = None
  rates, qv_peak, w_peak, foot_peak, pk = [], 0.0, 0.0, 0.0, 0.0
  fell = None
  for _ in range(n):
    if route:
      sim.command(route_cmd(sim))
    rec = sim.step()
    qt = sim._q_applied
    if qt_prev is not None:
      rates.append(np.abs(qt - qt_prev) / sim.ctrl_dt)
    qt_prev = qt.copy()
    qv_peak = max(qv_peak, float(np.abs(sim.d.qvel[io.vadr]).max()))
    w_peak = max(w_peak, float(np.linalg.norm(sim.d.qvel[io.root_v + 3:io.root_v + 6])))
    foot_peak = max(foot_peak, max(float(sim.d.xpos[b][2]) for b in sim.foot_ids))
    if person_gid is not None:
      sim._person_gid = person_gid
      pk = max(pk, person_contact(sim))
    fell = fell or sim.fallen(rec)
    if fell and stop_on_fall:
      break
  r = np.array(rates) if rates else np.zeros((1, 1))
  return {"fell": fell is not None, "target_rate_rms": float(np.sqrt((r ** 2).mean())),
          "target_rate_p99": float(np.percentile(r, 99)), "qvel_peak": qv_peak, "pelvis_w_peak": w_peak,
          "foot_peak_z": foot_peak, "person_peak_N": pk}


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--variant", type=int, default=None, help="index into VARIANTS (filters on the walker)")
  ap.add_argument("--name", default=None, help="custom run name (with --alpha/--rate/--observe-raw)")
  ap.add_argument("--alpha", type=float, default=1.0)
  ap.add_argument("--rate", type=float, default=None)
  ap.add_argument("--observe-raw", action="store_true")
  ap.add_argument("--out", default="results/4_smooth_motion/filters_and_calm_walkers")
  a = ap.parse_args()
  name, alpha, rate = VARIANTS[a.variant] if a.variant is not None else (a.name, a.alpha, a.rate)
  walker = OnnxWalker(Path(a.walker))
  filt = None if (alpha == 1.0 and rate is None) else ActionFilter(alpha, rate, observe_raw=a.observe_raw)
  out = {"variant": name, "alpha": alpha, "max_rate": rate}
  t0 = time.time()

  # walk
  sim = G1Sim(walker, scene_edit=PersonProxy().add_to)
  if filt is not None:
    sim.action_filter = filt
  sim.run(1.5)
  sim.command((SPEED, 0, 0))
  sim.run(2.0)
  m = smooth_metrics(sim, 300)
  vx = float(np.mean([r["vel_b"][0] for r in sim.log[-150:]]))
  out["walk"] = {**m, "vx": vx}

  # E1 pushes
  gid = sim._person_gid if hasattr(sim, "_person_gid") else None
  import mujoco
  gid = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "person")
  base = sim.snapshot()
  rows = []
  for side, imp, k, L in itertools.product((1, -1), (15, 20, 25, 30), range(0, 24, 4), (None, 0.8)):
    sim.restore(base)
    for _ in range(k):
      sim.step()
    yaw, R, p0 = _heading_frame(sim)
    F = imp / 0.1
    place_person(sim, None if L is None else tuple(p0 + R @ np.array([0.4, side * L])))
    sim.pushes.append(Push(sim.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0), "torso_link",
                           (0.0, 0.0, 0.25)))
    rows.append({"L": L, **smooth_metrics(sim, 150, gid)})
  for L in (None, 0.8):
    v = [r for r in rows if r["L"] == L]
    key = "push_noperson" if L is None else "push_person0.8"
    out[key] = {"n": len(v), "falls": sum(r["fell"] for r in v),
                "person_gt280": sum(r["person_peak_N"] > 280 for r in v),
                "person_peak_median": float(np.median([r["person_peak_N"] for r in v])),
                **{k: float(np.median([r[k] for r in v])) for k in
                   ("target_rate_rms", "target_rate_p99", "qvel_peak", "pelvis_w_peak", "foot_peak_z")}}

  # hallway scene
  hall = []
  for seed in (0, 1, 2):
    scene = make_scene("house_hallway", seed)
    s = G1Sim(walker, scene_edit=scene.add_to)
    if filt is not None:
      s.action_filter = filt
    w = Watch(s)
    s.run(1.5)
    snaps, tp = [], 0.0
    for t in WALK_TIMES:
      if walk(s, t - tp):
        break
      tp = t
      snaps.append(s.snapshot())
    for s0, side, imp, k in itertools.product(snaps, (1, -1), (20, 30), (0, 15)):
      s.restore(s0)
      walk(s, k * s.ctrl_dt)
      yaw, R, p = _heading_frame(s)
      F = imp / 0.1
      s.pushes.append(Push(s.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0), "torso_link",
                           (0.0, 0.0, 0.25)))
      touched, fell = False, None
      for _ in range(150):
        s.command(route_cmd(s))
        rec = s.step()
        touched = touched or w.step_contacts()[2]
        fell = fell or s.fallen(rec)
        if fell:
          break
      hall.append({"fell": fell is not None, "touched": touched})
  out["hallway"] = {"n": len(hall), "falls": sum(h["fell"] for h in hall),
                    "touched_furniture": sum(h["touched"] for h in hall),
                    "supported_recovery": sum(h["touched"] and not h["fell"] for h in hall)}
  o = Path(a.out)
  o.mkdir(parents=True, exist_ok=True)
  (o / f"{name}.json").write_text(json.dumps(out, indent=1, default=float))
  print(json.dumps(out, default=float), f"\n{time.time() - t0:.0f}s")


if __name__ == "__main__":
  main()
