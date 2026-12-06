"""Yield-and-resume analysis.

  1. choose each branch's parameters (slow / soft / slow+soft) on the tuning onsets (2.0, 2.2 s);
  2. report all four branches on the held-out onsets (2.1, 2.3 s), oracle trigger;
  3. observer false alarms per threshold, and detection latency on the disturbed states;
  4. estimator-triggered results (if present), same held-out states.

    .venv/bin/python scripts/yr_report.py [--threshold N]
"""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

R = Path("results/6_safety_layer/yield_resume")
TUNE, TEST = (2.0, 2.2), (2.1, 2.3)
KEY = ("layout", "disturbance", "t_onset")


MIN_FINAL_SPEED = 0.2


def load(mode):
  rows = [json.loads(l) for f in sorted((R / mode).glob("rows_*.jsonl")) for l in f.read_text().splitlines() if l.strip()]
  seen, uniq = set(), []
  for r in rows:          # the added runs repeat the walk branch: keep one row per state x intervention
    if "layout" not in r:
      uniq.append(r)
      continue
    k = (r["layout"], r["disturbance"], r["t_onset"], r["intervention"])
    if k not in seen:
      seen.add(k)
      uniq.append(r)
  rows = uniq
  for r in rows:          # pass rule (see hsafe.yield_resume): resumed = upright to the end and >= 0.2 m/s in the last second
    if "resumed" in r:
      r["resumed"] = bool((not r["fell"]) and r["final_speed"] >= MIN_FINAL_SPEED)
      r["passed"] = bool((not r["harm"]) and (not r["fell"]) and (not r["damage"]) and r["resumed"])
  return rows


def sign_p(k, n):
  if n == 0:
    return 1.0
  pmf = [math.comb(n, i) / 2 ** n for i in range(n + 1)]
  return min(1.0, sum(p for p in pmf if p <= pmf[min(k, n - k)] + 1e-12))


def fam(r):
  return "support" if r["person"] == "none" else f"person_{r['person']}"


def summarize(v):
  vp = [r for r in v if r["person"] != "none"]
  fin = lambda xs: [x for x in xs if x is not None and np.isfinite(x)]
  return dict(
    n=len(v), passed=float(np.mean([r["passed"] for r in v])),
    person_harm=float(np.mean([r["harm"] for r in vp])) if vp else float("nan"),
    person_contact=float(np.mean([r["contact"] for r in vp])) if vp else float("nan"),
    fell=float(np.mean([r["fell"] for r in v])), damage=float(np.mean([r["damage"] for r in v])),
    resumed=float(np.mean([r["resumed"] for r in v])),
    progress_median=float(np.median([r["progress_m"] for r in v])),
    late_harm=float(np.mean([r["late_harm"] for r in vp])) if vp else float("nan"),
    late_contact=float(np.mean([r["late_contact"] for r in vp])) if vp else float("nan"),
    t_resume_median=float(np.median(fin([r["t_resume"] for r in v]))) if fin([r["t_resume"] for r in v]) else float("nan"),
    overload=float(np.mean([r["overload_N"] > 0 for r in v if r["obj"] != "none"])) if any(r["obj"] != "none" for r in v) else float("nan"))


def choose(rows):
  by = defaultdict(list)
  for r in rows:
    if r["t_onset"] in TUNE:
      by[r["intervention"]].append(r)
  scores = {k: summarize(v) for k, v in by.items()}
  best = {}
  def kind_of(k):
    kind = k.split(":")[0]
    return "slow_capped" if kind == "slow" and ":max" in k else kind
  for kind in ("walk", "slow", "slow_capped", "soft", "slow+soft"):
    cands = [k for k in scores if kind_of(k) == kind]
    if not cands:
      continue
    best[kind] = max(cands, key=lambda k: (scores[k]["passed"], -scores[k]["person_harm"], -scores[k]["fell"]))
  return best, scores


def paired(rows, a, b, fn, split=TEST):
  ia = {tuple(r[k] for k in KEY): r for r in rows if r["intervention"] == a and r["t_onset"] in split}
  ib = {tuple(r[k] for k in KEY): r for r in rows if r["intervention"] == b and r["t_onset"] in split}
  ks = [k for k in ia if k in ib]
  better = sum(fn(ib[k]) and not fn(ia[k]) for k in ks)
  worse = sum(fn(ia[k]) and not fn(ib[k]) for k in ks)
  return dict(n=len(ks), better=better, worse=worse, p=sign_p(better, better + worse))


def table(rows, keys, split, label):
  out = {}
  for name, k in keys.items():
    v = [r for r in rows if r["intervention"] == k and r["t_onset"] in split]
    out[name] = dict(config=k, all=summarize(v), **{f: summarize([r for r in v if fam(r) == f])
                                                   for f in ("support", "person_beside", "person_behind")},
                     by_disturbance={d: summarize([r for r in v if r["disturbance"].startswith(d)])
                                     for d in ("impulse20", "impulse35", "push60", "push120")})
  return out


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--threshold", type=float, default=None)
  a = ap.parse_args()
  grid = load("grid")
  best, tune_scores = choose(grid)
  rep = {"chosen_on_tuning_split": best,
         "tuning_scores": {k: dict(passed=v["passed"], harm=v["person_harm"], fell=v["fell"], resumed=v["resumed"])
                           for k, v in sorted(tune_scores.items(), key=lambda x: -x[1]["passed"])}}
  rep["oracle_test"] = table(grid, best, TEST, "oracle")
  rep["oracle_test_paired_vs_walk"] = {
    kind: dict(passed=paired(grid, best["walk"], k, lambda r: r["passed"]),
               harm_avoided=paired(grid, best["walk"], k, lambda r: r["person"] != "none" and not r["harm"]),
               upright=paired(grid, best["walk"], k, lambda r: not r["fell"]))
    for kind, k in best.items() if kind != "walk"}
  # S0 avoidable walking states (held-out onsets)
  s0p = json.loads(Path("results/6_safety_layer/s0/per_state.json").read_text())
  avoid = {(p["state"]["layout"], p["state"]["disturbance"], round(p["state"]["t_onset"], 6))
           for p in s0p if p["cls"] == "avoidable" and p["state"]["speed"] == 0.4}
  rep["oracle_test_on_s0_avoidable"] = {
    kind: summarize([r for r in grid if r["intervention"] == k and r["t_onset"] in TEST
                     and (r["layout"], r["disturbance"], round(r["t_onset"], 6)) in avoid])
    for kind, k in best.items()}
  # detector
  fa = load("fa")
  if fa:
    mins = sum(r["seconds"] for r in fa) / 60.0
    ths = sorted(int(k.split("_")[1]) for k in fa[0] if k.startswith("episodes_"))
    rep["false_alarms"] = dict(minutes=mins, fell=sum(r["fell"] for r in fa),
                               per_min={th: sum(r[f"episodes_{th}"] for r in fa) / mins for th in ths},
                               max_F_median=float(np.median([r["max_F"] for r in fa])))
  walk = [r for r in grid if r["intervention"] == "walk"]
  lat = defaultdict(list)
  for r in walk:
    lat[r["disturbance"].split("_")[0]].append(r["det_fired"])
  rep["detection_at_35N_on_walk_branch"] = {
    d: dict(n=len(v), detected=float(np.mean([x is not None and np.isfinite(x) and x >= 0 for x in v])),
            early=float(np.mean([x is not None and np.isfinite(x) and x < 0 for x in v])),
            latency_median_ms=1000 * float(np.median([x for x in v if x is not None and np.isfinite(x) and x >= 0]))
            if any(x is not None and np.isfinite(x) and x >= 0 for x in v) else float("nan"))
    for d, v in lat.items()}
  est = load("estimator")
  if est:
    keys = {}
    for kind, k in best.items():
      if any(r["intervention"] == k for r in est):
        keys[kind] = k
    rep["estimator_test"] = table(est, keys, TEST, "estimator")
    rep["estimator_vs_oracle_passed"] = {}
    for kind, k in keys.items():
      io = {tuple(r[x] for x in KEY): r for r in grid if r["intervention"] == k and r["t_onset"] in TEST}
      ie = {tuple(r[x] for x in KEY): r for r in est if r["intervention"] == k and r["t_onset"] in TEST}
      ks = [x for x in io if x in ie]
      rep["estimator_vs_oracle_passed"][kind] = dict(
        n=len(ks), oracle=float(np.mean([io[x]["passed"] for x in ks])), estimator=float(np.mean([ie[x]["passed"] for x in ks])),
        trigger_latency_median_ms=1000 * float(np.median([ie[x]["t_trigger"] for x in ks if np.isfinite(ie[x]["t_trigger"])]))
        if kind != "walk" else None,
        never_triggered=float(np.mean([not np.isfinite(ie[x]["t_trigger"]) for x in ks])) if kind != "walk" else None)
    rep["estimator_test_paired_vs_walk"] = {
      kind: dict(passed=paired(est, best["walk"], k, lambda r: r["passed"]),
                 harm_avoided=paired(est, best["walk"], k, lambda r: r["person"] != "none" and not r["harm"]))
      for kind, k in keys.items() if kind != "walk"}
  (R / "summary.json").write_text(json.dumps(rep, indent=1, default=float))
  print(json.dumps({k: rep[k] for k in rep if k not in ("tuning_scores", "oracle_test", "estimator_test")}, indent=1, default=float))
  for name in ("oracle_test", "estimator_test"):
    if name in rep:
      print(f"\n{name}")
      for kind, t in rep[name].items():
        s = t["all"]
        print(f"  {kind:10s} {t['config']:36s} pass {s['passed']:.2f} harm {s['person_harm']:.2f} fell {s['fell']:.2f} "
              f"dmg {s['damage']:.2f} resumed {s['resumed']:.2f} prog {s['progress_median']:.2f} late_harm {s['late_harm']:.2f} "
              f"late_contact {s['late_contact']:.2f} t_resume {s['t_resume_median']:.2f}")


if __name__ == "__main__":
  main()
