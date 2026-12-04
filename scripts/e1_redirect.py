"""E1: can redirecting the existing walker's command avoid a person after a push?

States: walking straight, lateral chest push (left/right) x impulse x onset phase. From each pushed
state, branch every alternative command (issued `delay` after onset) x person placement
(absent, or a standing proxy at lateral distance L on the push side, 0.4 m ahead of the onset
position). Writes one CSV row per branch; scripts/e1_report.py classifies states.

    uv run python scripts/e1_redirect.py --walker sumo --shard 0 --nshards 1 --out results/2_person_avoidance/e1_redirection/sumo
"""

from __future__ import annotations

import argparse
import csv
import itertools
import time
from pathlib import Path

import numpy as np

from hsafe import manifest
from hsafe.redirect import PersonProxy, _heading_frame, branch, command_set
from hsafe.sim import G1Sim, Push
from hsafe.walker import SUMO_POLICY, OnnxWalker

SPEED = 0.6
IMPULSES = (15, 20, 25, 30)          # N s, chest, around the m3 walking boundary (first falls 20-30)
ONSETS = range(0, 24, 4)             # ticks after the warm-up snapshot: 6 onsets over 0.48 s
DELAYS = (0, 5)                      # ticks: command change at onset, or 100 ms later
PERSON_L = (None, 0.5, 0.8, 1.1, 1.5, 2.0)   # proxy axis distance from route, push side, m
AHEAD = 0.4                          # m ahead of the onset position along the route
HORIZON = 3.0


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", default="sumo", help="'sumo' or a path to an exported ONNX policy")
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", default="results/2_person_avoidance/e1_redirection/sumo")
  ap.add_argument("--quick", action="store_true")
  a = ap.parse_args()
  walker = OnnxWalker(SUMO_POLICY if a.walker == "sumo" else Path(a.walker))
  sim = G1Sim(walker, scene_edit=PersonProxy().add_to)
  sim.run(1.5)
  sim.command((SPEED, 0, 0))
  sim.run(3.0)
  base = sim.snapshot()

  states = list(itertools.product((+1, -1), IMPULSES, ONSETS))
  if a.quick:
    states = [(+1, 25, 0)]
  states = states[a.shard::a.nshards]
  rows, t0 = [], time.time()
  for side, imp, k in states:
    sim.restore(base)
    for _ in range(k):
      sim.step()
    snap = sim.snapshot()
    frame = _heading_frame(sim)
    yaw, R, p0 = frame
    F = imp / 0.1
    push = Push(sim.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0),
                "torso_link", (0.0, 0.0, 0.25))
    for (cname, cmd), delay, L in itertools.product(command_set(SPEED, side, walker.uses_hands).items(), DELAYS, PERSON_L):
      xy = None if L is None else tuple(p0 + R @ np.array([AHEAD, side * L]))
      r = branch(sim, snap, push, side, cmd, delay, xy, HORIZON, frame)
      rows.append({"walker": a.walker if a.walker == "sumo" else Path(a.walker).parent.name,
                   "side": side, "impulse": imp, "onset_k": k, "cmd": cname, "delay": delay,
                   "person": "absent" if L is None else f"{L:.1f}", **r})
    print(f"[{time.time() - t0:6.1f}s] side={side:+d} imp={imp} onset={k}: "
          f"{sum(r['fell'] for r in rows[-len(PERSON_L) * len(DELAYS) * len(command_set(SPEED, side, walker.uses_hands)):])} falls, "
          f"{sum(r['person_contact'] for r in rows[-len(PERSON_L) * len(DELAYS) * len(command_set(SPEED, side, walker.uses_hands)):])} contacts", flush=True)
  out = Path(a.out)
  (out / "shards").mkdir(parents=True, exist_ok=True)
  p = out / "shards" / f"shard{a.shard:03d}of{a.nshards:03d}.csv"
  with p.open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
  if a.shard == 0:
    manifest.write(out / "manifest.json", walker, {"speed": SPEED, "impulses": IMPULSES,
                   "onsets": list(ONSETS), "delays": DELAYS, "person_L": PERSON_L, "ahead": AHEAD})
  print(f"wrote {len(rows)} rows to {p}")


if __name__ == "__main__":
  main()
