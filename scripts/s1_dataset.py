"""Supervisor training data: random pushed states x every candidate command, decided 100 ms after onset.

State distribution (wider than E1, so the supervisor is not fit to the benchmark):
  walking speed {0, 0.3, 0.6, 0.9} m/s, onset uniform over one 0.6 s gait cycle,
  chest push 0.1 s, 10-35 N s, direction lateral-biased (60 % within 30 deg of lateral, else uniform),
  application height 0-0.3 m above the torso origin,
  person absent (20 %) or standing at lateral 0.4-2.0 m (push side 70 %), -0.6..1.5 m ahead.
The prefix up to the decision tick is simulated once; every command branches from that snapshot.

    uv run python scripts/s1_dataset.py --walker <onnx> --shard 0 --nshards 32 --n 200 --out results/2_person_avoidance/supervisor/data
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from hsafe.redirect import PersonProxy, place_person
from hsafe.sim import G1Sim, Push
from hsafe.supervisor import CMD_NAMES, DECISION_TICKS, candidates, features, heading, person_geom, rollout

SPEEDS = (0.0, 0.3, 0.6, 0.9)
HORIZON = 3.0


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--n", type=int, default=200, help="states per shard")
  ap.add_argument("--out", required=True)
  ap.add_argument("--seed-offset", type=int, default=0, help="1000 for a held-out set")
  ap.add_argument("--focus", action="store_true",
                  help="conflict-focused: person at 0.4-1.3 m, push side 85 %%, absent 5 %%, 15-35 N s")
  a = ap.parse_args()
  from hsafe.walker import OnnxWalker
  walker = OnnxWalker(Path(a.walker))
  sim = G1Sim(walker, scene_edit=PersonProxy().add_to)
  gid = person_geom(sim)
  bases = {}
  for v in SPEEDS:
    sim.reset()
    sim.run(1.5)
    sim.command((v, 0.0, 0.0))
    sim.run(3.0)
    bases[v] = sim.snapshot()
  rng = np.random.default_rng(a.seed_offset + a.shard)
  horizon = int(round(HORIZON / sim.ctrl_dt)) - DECISION_TICKS
  F, Y, M = [], [], []
  t0 = time.time()
  for i in range(a.n):
    v = float(rng.choice(SPEEDS))
    sim.restore(bases[v])
    for _ in range(int(rng.integers(0, 30))):
      sim.step()
    yaw, R, p0 = heading(sim)
    if rng.random() < 0.6:
      ang = rng.choice([-1, 1]) * np.pi / 2 + rng.uniform(-np.pi / 6, np.pi / 6)
    else:
      ang = rng.uniform(-np.pi, np.pi)
    imp = rng.uniform(15, 35) if a.focus else rng.uniform(10, 35)
    dir_w = R @ np.array([np.cos(ang), np.sin(ang)])
    push = Push(sim.t, 0.1, (*(dir_w * imp / 0.1), 0.0), "torso_link", (0.0, 0.0, rng.uniform(0.0, 0.3)))
    push_side = 1 if np.sin(ang) >= 0 else -1
    p_abs, l_hi, p_same = (0.05, 1.3, 0.85) if a.focus else (0.2, 2.0, 0.7)
    if rng.random() < p_abs:
      pxy, L, pside, ahead = None, np.nan, 0, np.nan
    else:
      L, ahead = rng.uniform(0.4, l_hi), rng.uniform(-0.6, 1.5)
      pside = push_side if rng.random() < p_same else -push_side
      pxy = tuple(p0 + R @ np.array([ahead, pside * L]))
    place_person(sim, pxy)
    sim.pushes.append(push)
    pre_peak, pre_fall = 0.0, None
    for _ in range(DECISION_TICKS):
      rec = sim.step()
      sim._person_gid = gid
      from hsafe.redirect import person_contact
      pre_peak = max(pre_peak, person_contact(sim))
      pre_fall = pre_fall or sim.fallen(rec)
    f, side = features(sim, v, pxy)
    snap = sim.snapshot()
    cands = candidates(v, side)
    y = []
    for n in CMD_NAMES:
      r = rollout(sim, snap, cands[n], horizon, gid)
      peak = max(pre_peak, r["peak_N"])
      y.append([float(r["fell"] or pre_fall is not None), peak, float(peak > 1.0), r["final_lateral"]])
    F.append(f)
    Y.append(y)
    M.append([v, imp, ang, L, pside, ahead, push_side, side])
    if i % 20 == 0:
      print(f"[{time.time() - t0:6.1f}s] {i}/{a.n}", flush=True)
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  np.savez_compressed(out / f"shard{a.shard:03d}of{a.nshards:03d}.npz", F=np.array(F), Y=np.array(Y),
                      M=np.array(M), cmd_names=np.array(CMD_NAMES))
  if a.shard == 0:
    (out / "config.json").write_text(json.dumps({"walker": a.walker, "speeds": SPEEDS, "horizon": HORIZON,
                                                 "decision_ticks": DECISION_TICKS}, indent=1))
  print(f"wrote {len(F)} states in {time.time() - t0:.0f}s")


if __name__ == "__main__":
  main()
