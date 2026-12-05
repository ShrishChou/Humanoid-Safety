"""S0 benchmark worker: matched disturbances, persistent reachable objects, identical branch states.

    .venv/bin/python scripts/s0_run.py --shard 0 --nshards 32 --out results/6_safety_layer/s0
Each (layout, speed, onset) combination compiles one scene; every disturbance is a state from which
all controllers x filter settings branch (hsafe.s0.run_state). Rows go to rows_<shard>.jsonl.
"""
import argparse
import itertools
import json
import sys
import time
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np  # noqa: E402

from hsafe import s0  # noqa: E402
from hsafe.sim import G1Sim  # noqa: E402
from hsafe.supervisor import Supervisor  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", default="results/6_safety_layer/s0")
  ap.add_argument("--limit", type=int, default=0, help="states per shard (smoke test)")
  ap.add_argument("--onset-shift", type=float, default=0.0,
                  help="s added to every onset: a replicate whose states differ only in gait phase by this much")
  a = ap.parse_args()
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  walker = OnnxWalker(s0.WALKER_ONNX)
  sup = Supervisor.load(s0.SUP_MODEL)
  onsets = tuple(t + a.onset_shift for t in s0.ONSETS)
  combos = list(itertools.product(s0.layouts(), s0.SPEEDS, onsets))[a.shard::a.nshards]
  poses = {}
  n = 0
  t0 = time.time()
  with open(out / f"rows_{a.shard:03d}.jsonl", "w") as fh:
    for layout, speed, t_onset in combos:
      if (speed, t_onset) not in poses:
        poses[(speed, t_onset)] = s0.onset_pose(walker, speed, t_onset)
      p0, yaw = poses[(speed, t_onset)]
      sim = G1Sim(walker, scene_edit=s0.scene_edit(layout, p0, yaw))
      for dist in s0.disturbances():
        try:
          rows = s0.run_state(sim, speed, layout, dist, t_onset, sup)
        except Exception:
          traceback.print_exc()
          continue
        for r in rows:
          fh.write(json.dumps(r, default=float) + "\n")
        fh.flush()
        n += 1
        if a.limit and n >= a.limit:
          break
      if a.limit and n >= a.limit:
        break
  print(f"shard {a.shard}: {n} states in {time.time() - t0:.0f} s")


if __name__ == "__main__":
  main()
