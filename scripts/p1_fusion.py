"""Phase 1: fused disturbance detector = physics observer (v2) OR learned classifier, thresholds chosen
jointly for <= 0.1 false alarms per minute; reports detection rate and latency per disturbance type.

    python scripts/p1_fusion.py --data <dir>/heldout_v2 <dir>/shift_reach --learned <dir>/learned_hybrid
"""
from __future__ import annotations

import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from p1_eval import FA_TARGET, TYPES, detection, load, scores


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--data", nargs="+", required=True)
  ap.add_argument("--learned", required=True)
  ap.add_argument("--observer", default="obs:v2_nom")
  ap.add_argument("--out", default="results/5_safe_control_system/phase1_force_estimation")
  a = ap.parse_args()
  res = {}
  for d in a.data:
    eps = load(Path(d))
    off = np.r_[0, np.cumsum([len(e["t"]) for e in eps])[:-1]]
    so = scores(eps, a.observer)
    preds = np.load(Path(a.learned) / f"pred_{Path(d).name}.npz")
    sl = scores(eps, str(a.learned), preds, off)
    best = None
    for t1, t2 in itertools.product(np.arange(30, 130, 5.0), 1 - np.logspace(-2, -5, 16)):
      comb = [{"s": np.maximum(x["s"] / t1, y["s"] / t2), "F": x["F"], "G": x["G"]} for x, y in zip(so, sl)]
      lat, fa = detection(eps, comb, 1.0)
      if fa > FA_TARGET:
        continue
      rate = np.mean([np.mean(np.isfinite(v)) for v in lat.values()])
      if best is None or rate > best[0]:
        best = (rate, t1, t2, fa, lat)
    rate, t1, t2, fa, lat = best
    res[Path(d).name] = {"observer_N": t1, "learned_p": t2, "false_alarms_per_min": fa, "mean_detected": rate,
                         "detected": {TYPES[k]: float(np.mean(np.isfinite(v))) for k, v in lat.items()},
                         "latency_ms": {TYPES[k]: float(np.nanmedian(v) * 1000) if np.isfinite(v).any() else None
                                        for k, v in lat.items()}}
    print(Path(d).name, json.dumps(res[Path(d).name], default=float))
  (Path(a.out) / f"fusion_{Path(a.learned).name}.json").write_text(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
  main()
