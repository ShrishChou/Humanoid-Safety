"""Milestone 3: baseline difficulty map for the nominal walker (no recovery layer).

Push trials: finite 0.1 s force on the robot, swept over speed x direction (body frame) x impulse x
application point x onset phase (12 onsets spanning one 0.48 s stride, all branched from the same
steady-walking snapshot). Each onset also gets an unpushed reference branch, so route deviation is
measured against the identical undisturbed future.

Slip trials: a low-friction floor patch ahead of the walker, swept over friction and placement
(which sets the gait phase at which a foot lands on it).

Every trial is regenerable bit-for-bit from its row (see hsafe.sweep.replay_trial), so raw
trajectories are not stored.

    uv run python scripts/m3_push_sweep.py --shard 0 --nshards 1 --out results/1_walker_baselines/sumo/push_map
"""

from __future__ import annotations

import argparse
import csv
import itertools
import time
from pathlib import Path

from hsafe import manifest
from hsafe.sweep import PUSH_GRID, SLIP_GRID, run_push_condition, run_slip_condition
from hsafe.walker import SUMO_POLICY, OnnxWalker


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", default="results/1_walker_baselines/sumo/push_map")
  ap.add_argument("--walker", default="sumo", help="'sumo' or a path to an exported ONNX policy")
  ap.add_argument("--quick", action="store_true", help="tiny grid for a smoke test")
  a = ap.parse_args()
  out = Path(a.out)
  (out / "shards").mkdir(parents=True, exist_ok=True)

  push_conds = list(itertools.product(PUSH_GRID["speed"], PUSH_GRID["point"], PUSH_GRID["dir_deg"]))
  slip_conds = list(itertools.product(SLIP_GRID["speed"], SLIP_GRID["mu"]))
  jobs = [("push", c) for c in push_conds] + [("slip", c) for c in slip_conds]
  if a.quick:
    jobs = [("push", (0.6, "chest", 90)), ("slip", (0.6, 0.05))]
  jobs = jobs[a.shard::a.nshards]

  walker = OnnxWalker(SUMO_POLICY if a.walker == "sumo" else Path(a.walker))
  rows: list[dict] = []
  t0 = time.time()
  for kind, c in jobs:
    fn = run_push_condition if kind == "push" else run_slip_condition
    r = fn(walker, *c, quick=a.quick)
    rows += r
    nf = sum(x["fell"] for x in r)
    print(f"[{time.time() - t0:6.1f}s] {kind} {c}: {len(r)} trials, {nf} falls", flush=True)

  path = out / "shards" / f"shard{a.shard:03d}of{a.nshards:03d}.csv"
  keys = sorted({k for r in rows for k in r})
  with path.open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(rows)
  if a.shard == 0:
    manifest.write(out / "manifest.json", walker, {"push_grid": PUSH_GRID, "slip_grid": SLIP_GRID})
  print(f"wrote {len(rows)} rows to {path} in {time.time() - t0:.0f}s")


if __name__ == "__main__":
  main()
