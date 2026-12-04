"""Milestone 1: reproduce the nominal walker in the CPU harness.

Stand, then walk straight at several speeds and several initial phases (command onset delay).
Logs commanded vs achieved velocity, tracking error of joint targets, gait statistics, actuator
saturation and palm clearance (hand capsule to floor and to the rest of the robot). Saves a replay
(qpos @ 50 Hz) per run and the configuration manifest.

    uv run python scripts/m1_walker_check.py [--out results/1_walker_baselines/sumo/walker_check]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from hsafe import manifest
from hsafe.gait import gait_stats
from hsafe.sim import G1Sim
from hsafe.walker import SUMO_POLICY, OnnxWalker

SPEEDS = (0.0, 0.3, 0.6, 1.0)
ONSETS = (0.0, 0.13, 0.27, 0.41, 0.55)   # command onset delays after a 1.5 s stand, s


def palm_clearance(sim: G1Sim) -> tuple[float, float]:
  m, d = sim.m, sim.d
  hands = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"robot/{s}_hand_collision")
           for s in ("left", "right")]
  floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "terrain")
  ft = np.zeros(6)
  to_floor = min(mujoco.mj_geomDistance(m, d, h, floor, 2.0, ft) for h in hands)
  # nearest robot geom that is not on the same arm chain (the hand is allowed near its own wrist)
  body = []
  for h in hands:
    arm = m.geom_bodyid[h]
    chain = set()
    b = arm
    while b > 0 and "shoulder" not in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""):
      chain.add(b)
      b = m.body_parentid[b]
    chain.add(b)
    for g in range(m.ngeom):
      if (m.geom_contype[g] or m.geom_conaffinity[g]) and m.geom_bodyid[g] in sim.robot_bodies \
          and m.geom_bodyid[g] not in chain:
        body.append(mujoco.mj_geomDistance(m, d, h, g, 1.0, ft))
  return float(to_floor), float(min(body))


def run_one(speed: float, onset: float, walker=None) -> tuple[dict, np.ndarray]:
  sim = G1Sim(walker)
  fall = sim.run(1.5)
  if onset:
    fall = fall or sim.run(onset)
  sim.command((speed, 0.0, 0.0))
  qpos, clear = [], []
  n = int(round(8.0 / sim.ctrl_dt))
  for k in range(n):
    rec = sim.step()
    qpos.append(sim.d.qpos.copy())
    if k % 5 == 0:
      clear.append(palm_clearance(sim))
    fall = fall or sim.fallen(rec)
    if fall:
      break
  ss = sim.log[len(sim.log) // 2:]     # steady-state: last half of the walk
  vel = np.array([r["vel_b"] for r in ss])
  clear = np.array(clear)
  res = {
    "speed": speed, "onset": onset, "fall": fall,
    "vx_mean": float(vel[:, 0].mean()), "vx_err": float(abs(vel[:, 0].mean() - speed)),
    "vy_mean": float(vel[:, 1].mean()),
    "yaw_drift_deg": float(np.degrees(np.arctan2(sim.log[-1]["pos"][1], max(sim.log[-1]["pos"][0], 1e-3)))),
    "track_err_p95": float(np.percentile([r["track_err"] for r in ss], 95)),
    "sat_frac_mean": float(np.mean([r["sat_frac"] for r in sim.log])),
    "sat_any_frac": float(np.mean([r["sat_any"] for r in sim.log])),
    "palm_floor_min": float(clear[:, 0].min()), "palm_body_min": float(clear[:, 1].min()),
    "max_tilt": float(max(r["tilt"] for r in sim.log)),
    **gait_stats(ss),
  }
  return res, np.array(qpos, np.float32)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--out", default="results/1_walker_baselines/sumo/walker_check")
  ap.add_argument("--walker", default="sumo", help="'sumo' or a path to an exported ONNX policy")
  a = ap.parse_args()
  walker = OnnxWalker(SUMO_POLICY if a.walker == "sumo" else Path(a.walker))
  out = Path(a.out)
  (out / "replays").mkdir(parents=True, exist_ok=True)
  rows = []
  for v in SPEEDS:
    for o in ONSETS:
      r, q = run_one(v, o, walker)
      rows.append(r)
      np.savez_compressed(out / "replays" / f"walk_v{v:.1f}_o{o:.2f}.npz", qpos=q, dt=0.02)
      print(f"v={v:.1f} onset={o:.2f} fall={r['fall']} vx={r['vx_mean']:+.2f} vy={r['vy_mean']:+.2f} "
            f"period={r['stride_period']:.2f}s DS={r['double_support']:.2f} sat={r['sat_any_frac']:.3f} "
            f"track95={r['track_err_p95']:.3f} palm_floor={r['palm_floor_min']:.2f} "
            f"palm_body={r['palm_body_min']:.3f}")
  (out / "walker_check.json").write_text(json.dumps(rows, indent=1))
  manifest.write(out / "manifest.json", walker, {"speeds": SPEEDS, "onsets": ONSETS})


if __name__ == "__main__":
  main()
