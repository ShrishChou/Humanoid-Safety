"""First handoff for the transferable-supervisor brief: compile registry, admission replays, exact
evaluation split, detection/false-alarm curves, fault confusion, closed-loop rescue vs induced
failure, and throughput into results/7_supervisor/handoff.json (+ split manifest).

    .venv/bin/python scripts/handoff_report.py
"""
import glob
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from yr_report import TEST, load as yr_load, sign_p  # noqa: E402

R = Path("results")
OUT = R / "7_supervisor"
STREAMS = Path.home() / "orcd/scratch/hsafe_streams"


def rows_dir(d):
  out = {}
  for f in sorted(glob.glob(str(d) + "/rows_*.jsonl")):
    for l in open(f):
      r = json.loads(l)
      out[(r["layout"], r["disturbance"], r["t_onset"], r["intervention"])] = r
  return out


def wp1():
  a = rows_dir(R / "6_safety_layer/yield_resume/estimator")
  b = rows_dir(R / "6_safety_layer/wp1_repro/estimator")
  ks = sorted(set(a) & set(b))
  fields = ("person_N", "fell", "damage", "passed", "t_trigger", "final_speed", "progress_m", "harm")
  same = lambda x, y: (x == y) or (isinstance(x, float) and isinstance(y, float) and math.isnan(x) and math.isnan(y))
  diff = [k for k in ks if not all(same(a[k][f], b[k][f]) for f in fields)]
  test = [k for k in a if k[2] in TEST]
  cnt = lambda rows, iv: sum(rows[k]["passed"] for k in test if k[3] == iv and k in rows)
  person = [k for k in test if k[3] == "walk" and a[k]["person"] != "none"]
  return dict(revision="4c6f440", committed_rows=len(a), rerun_rows=len(b), compared=len(ks), rows_with_any_difference=len(diff),
              walk_pass=f"{cnt(a, 'walk')}/{sum(1 for k in test if k[3] == 'walk')}",
              pause_pass=f"{cnt(a, 'slow:v0:h0.8')}/{sum(1 for k in test if k[3] == 'slow:v0:h0.8')}",
              rerun_walk_pass=cnt(b, "walk"), rerun_pause_pass=cnt(b, "slow:v0:h0.8"),
              person_present=len(person), person_beside=sum(a[k]["person"] == "beside" for k in person),
              person_behind=sum(a[k]["person"] == "behind" for k in person))


def admission():
  out = {}
  for model in ("native", "dex3"):
    clips = [json.loads(Path(p).read_text()) for p in sorted(glob.glob(str(OUT / f"admission/supermimic_{model}/clip_*.json")))]
    if not clips:
      continue
    pub = json.loads((Path.home() / "ext/supermimic/checkpoints/g1-lafan1-040000/evaluation.json").read_text())["per_clip"]
    d = np.array([c["norm_return"] - pub[c["clip"]] for c in clips])
    out[f"supermimic_{model}"] = dict(
      clips=len(clips), failed=sum(c["failed"] for c in clips), failed_published=0,
      mean_norm_return=float(np.mean([c["norm_return"] for c in clips])), mean_published=float(np.mean([pub[c["clip"]] for c in clips])),
      mean_diff=float(d.mean()), max_abs_diff=float(np.abs(d).max()), worst=sorted(((round(float(x), 4), c["clip"]) for x, c in zip(d, clips)))[:3],
      ms_per_step_median=float(np.median([c.get("ms_per_step", np.nan) for c in clips])) if model == "native" else None)
  return out


def clean_baselines():
  out = {}
  for c in ("dex3", "sumo", "apex", "supermimic"):
    metas = []
    for p in sorted((STREAMS / c).glob(f"{c}_clean_*.npz")):
      z = np.load(p)
      m = json.loads(str(z["meta"]))
      v = z["qvel"][:, :2]
      metas.append(dict(fell=bool(m["fell"]), seconds=float(z["t"][-1] - z["t"][0]), clip=m.get("clip_name"),
                        sm_term=m.get("sm_terminated")))
    if metas:
      hrs = sum(x["seconds"] for x in metas) / 3600
      out[c] = dict(episodes=len(metas), hours=hrs, falls=sum(x["fell"] for x in metas),
                    sm_terminated=sum(bool(x["sm_term"]) for x in metas) if c == "supermimic" else None)
  return out


def closed_loop():
  out = {}
  for name, d in (("dex3", "yield_resume/estimator"), ("sumo", "yield_resume_sumo/estimator")):
    p = R / "6_safety_layer" / d
    if not p.exists():
      continue
    rows = [json.loads(l) for f in sorted(p.glob("rows_*.jsonl")) for l in f.read_text().splitlines() if l.strip()]
    for r in rows:
      r["resumed"] = bool((not r["fell"]) and r["final_speed"] >= 0.2)
      r["passed"] = bool((not r["harm"]) and (not r["fell"]) and (not r["damage"]) and r["resumed"])
    idx = {(r["layout"], r["disturbance"], r["t_onset"], r["intervention"]): r for r in rows}
    res = {}
    for iv in ("slow:v0:h0.8", "slow:v0:h0.8:max0.5"):
      for grp, cond in (("shoves", lambda k: k[1].startswith("impulse")), ("pushes", lambda k: k[1].startswith("push")), ("all", lambda k: True)):
        ks = [k for k in idx if k[3] == "walk" and k[2] in TEST and cond(k) and (k[0], k[1], k[2], iv) in idx]
        w = [idx[k] for k in ks]
        c = [idx[(k[0], k[1], k[2], iv)] for k in ks]
        rescued = sum((not a["passed"]) and b["passed"] for a, b in zip(w, c))
        induced = sum(a["passed"] and not b["passed"] for a, b in zip(w, c))
        harm_prevented = sum(a["harm"] and not b["harm"] for a, b in zip(w, c))
        harm_introduced = sum(b["harm"] and not a["harm"] for a, b in zip(w, c))
        falls_prev = sum(a["fell"] and not b["fell"] for a, b in zip(w, c))
        falls_intro = sum(b["fell"] and not a["fell"] for a, b in zip(w, c))
        res[f"{iv}|{grp}"] = dict(n=len(ks), walk_pass=sum(a["passed"] for a in w), intervention_pass=sum(b["passed"] for b in c),
                                  rescued=rescued, induced=induced, p=sign_p(rescued, rescued + induced),
                                  person_crossings_prevented=harm_prevented, person_crossings_introduced=harm_introduced,
                                  falls_prevented=falls_prev, falls_introduced=falls_intro,
                                  trigger_latency_median_ms=1000 * float(np.nanmedian([b["t_trigger"] for b in c])))
    out[name] = res
  return out


def splits():
  s = {
    "yield_resume (S0 walking states)": {"tune": "onsets 2.0, 2.2 s", "test": "onsets 2.1, 2.3 s",
                                         "states": "16 layouts x 8 disturbances x 4 onsets at 0.4 m/s = 512; test 256"},
    "shadow detection": {
      "calibration (fit sigma, thresholds, persistence; frozen)": "dex3 clean episodes with i % 4 == 0 (60 x 30 s)",
      "fault subset": "clean episodes with i % 4 == 1 of every controller, + all disturbed episodes",
      "test": "all other clean episodes of every controller, and all disturbed episodes",
      "controller holdout": {"new controller, familiar behaviour (walking)": ["sumo", "apex (provisional)"],
                             "new controller, new behaviours (LAFAN1 tracking)": ["supermimic"],
                             "new behaviour, familiar controller": "not yet available: dex3 has one behaviour family (walk + reach); "
                                                                   "needs a second dex3 behaviour or a second controller sharing behaviours"},
      "seeds": "clean i -> command schedule seed 1000 + i; disturbed k -> 2000 + k; detector noise seed = episode index + 17 "
               "(shared across fault variants)"},
  }
  return s


def main():
  OUT.mkdir(parents=True, exist_ok=True)
  shadow = OUT / "shadow/summary.json"
  rep = dict(wp1=wp1(), admission=admission(), clean_baselines=clean_baselines(), closed_loop=closed_loop(),
             detection=json.loads(shadow.read_text()) if shadow.exists() else None, splits=splits(),
             registry=json.loads((OUT / "registry.json").read_text()) if (OUT / "registry.json").exists() else None)
  (OUT / "splits.json").write_text(json.dumps(rep["splits"], indent=1))
  (OUT / "handoff.json").write_text(json.dumps(rep, indent=1, default=float))
  print(json.dumps({k: v for k, v in rep.items() if k not in ("registry", "detection", "splits")}, indent=1, default=float))


if __name__ == "__main__":
  main()
