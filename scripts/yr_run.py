"""Yield-and-resume benchmark worker (hsafe.yield_resume), walking states of S0 (0.4 m/s).

    --mode grid        oracle trigger, every intervention in yield_resume.grid() (+ walk with the detector)
    --mode estimator   observer-triggered, the interventions given by --configs (keys), at --threshold N
    --mode fa          undisturbed walking: observer false-alarm episodes per threshold
"""
import argparse
import itertools
import json
import sys
import time
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from hsafe import s0, yield_resume as yr  # noqa: E402
from hsafe.sim import G1Sim  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--mode", default="grid", choices=("grid", "estimator", "fa"))
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", default="results/6_safety_layer/yield_resume")
  ap.add_argument("--configs", default="", help="comma-separated intervention keys (estimator mode)")
  ap.add_argument("--threshold", type=float, default=35.0)
  ap.add_argument("--limit", type=int, default=0)
  ap.add_argument("--tag", default="", help="prefix for the row files (keeps added runs beside the grid)")
  ap.add_argument("--walker", default="dex3", choices=("dex3", "sumo"),
                  help="sumo: the SUMO velocity walker on the same Dex3 model (embodiment shift for SUMO)")
  a = ap.parse_args()
  out = Path(a.out) / a.mode
  out.mkdir(parents=True, exist_ok=True)
  if a.walker == "sumo":
    from hsafe.walker import SUMO_POLICY
    walker = OnnxWalker(SUMO_POLICY)
    walker.scene = "g1dex3_flat"
  else:
    walker = OnnxWalker(s0.WALKER_ONNX)
  t0 = time.time()
  if a.mode == "fa":
    rows = yr.false_alarms(walker, seconds=20.0, onsets=[0.05 * k for k in range(a.shard, 64, a.nshards)], seed=1000 * a.shard)
    (out / f"rows_{a.shard:03d}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    print(f"fa shard {a.shard}: {len(rows)} runs in {time.time() - t0:.0f} s")
    return
  grid = {iv.key: iv for iv in yr.grid() + yr.extra()}
  ivs = (list(grid.values()) if not a.configs else [grid["walk"]] + [grid[k] for k in a.configs.split(",")]) \
      if a.mode == "grid" else [grid[k] for k in a.configs.split(",")]
  if a.mode == "estimator":
    ivs = [grid["walk"]] + [iv for iv in ivs if iv.kind != "walk"]
  combos = list(itertools.product(s0.layouts(), s0.ONSETS))[a.shard::a.nshards]
  poses, n = {}, 0
  with open(out / f"rows_{a.tag}{a.shard:03d}.jsonl", "w") as fh:
    for layout, t_onset in combos:
      if t_onset not in poses:
        poses[t_onset] = s0.onset_pose(walker, yr.SPEED, t_onset)
      p0, yaw0 = poses[t_onset]
      sim = G1Sim(walker, scene_edit=s0.scene_edit(layout, p0, yaw0))
      for di, dist in enumerate(s0.disturbances()):
        try:
          snap, push, yaw = yr.branch_state(sim, t_onset, dist)
          base = dict(layout=layout.name, obj=layout.obj or "none", person=layout.person or "none",
                      disturbance=dist.name, speed=yr.SPEED, t_onset=t_onset)
          seed = yr.state_seed(layout.name, dist.name, t_onset)
          for iv in ivs:
            trig = "oracle" if a.mode == "grid" else "estimator"
            r = yr.rollout(sim, snap, push, dist, t_onset, yaw, iv, trigger=trig, threshold=a.threshold, seed=seed)
            fh.write(json.dumps({**base, **r}, default=float) + "\n")
          fh.flush()
        except Exception:
          traceback.print_exc()
        n += 1
        if a.limit and n >= a.limit:
          break
      if a.limit and n >= a.limit:
        break
  print(f"{a.mode} shard {a.shard}: {n} states in {time.time() - t0:.0f} s")


if __name__ == "__main__":
  main()
