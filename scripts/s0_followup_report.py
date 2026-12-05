"""S0 follow-ups: contact anatomy, S1 filter ablation, and robustness of the avoidability classes to a
10 ms shift of the push onset.

    .venv/bin/python scripts/s0_followup_report.py
"""
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s0_report import STATE_KEY, avoidability, binom_two_sided, controller_table, load  # noqa: E402

R = Path("results/6_safety_layer")
HARM = 140.0


def main() -> None:
  out = {}
  # --- anatomy and ablation
  ex = [json.loads(l) for f in sorted((R / "s0_extra").glob("rows_*.jsonl")) for l in f.read_text().splitlines()]
  harm = [r for r in ex if r["variant"] == "off" and r["person"] != "none" and r["person_N"] > HARM]
  out["anatomy"] = dict(
    n_harmful=len(harm),
    hit_group=dict(Counter(r["hit_group"] for r in harm).most_common()),
    hit_while_upright=float(np.mean([r["hit_before_fall"] for r in harm])),
    robot_fell=float(np.mean([r["fell"] for r in harm])),
    via_object=float(np.mean([r["person_object_N"] > r["person_robot_N"] for r in harm])),
    by_family={fam: dict(Counter(r["hit_group"] for r in harm if r["person"] == fam).most_common()) for fam in ("beside", "behind")},
    tilt_at_peak_median=float(np.median([r["tilt_at_peak"] for r in harm])))
  idx = {(tuple(r[k] for k in STATE_KEY), r["variant"]): r for r in ex}
  abl = {}
  for v in ("rate_only", "cap_only"):
    pairs = [(idx[(s, "off")], r) for (s, vv), r in idx.items() if vv == v and (s, "off") in idx]
    def disc(fn):
      h = sum(fn(a) and not fn(b) for a, b in pairs)
      k = sum(fn(b) and not fn(a) for a, b in pairs)
      return dict(helped=h, hindered=k, p=binom_two_sided(min(h, k), h + k))
    abl[v] = dict(n=len(pairs), fall=disc(lambda r: r["fell"]),
                  harm=disc(lambda r: r["person"] != "none" and r["person_N"] > HARM),
                  fell_off=float(np.mean([a["fell"] for a, b in pairs])), fell_on=float(np.mean([b["fell"] for a, b in pairs])))
  out["filter_ablation_walker"] = abl
  # --- replicate (onsets +10 ms): class agreement per state and aggregate rates
  a_rows = [r for r in load(R / "s0") if not r["pre_fall"]]
  b_rows = [r for r in load(R / "s0_replicate_shift10ms") if not r["pre_fall"]]
  for r in b_rows:
    r["t_onset"] = round(r["t_onset"] - 0.01, 6)
  for r in a_rows:
    r["t_onset"] = round(r["t_onset"], 6)
  _, pa = avoidability(a_rows)
  _, pb = avoidability(b_rows)
  ca = {tuple(p["state"][k] for k in STATE_KEY): p["cls"] for p in pa}
  cb = {tuple(p["state"][k] for k in STATE_KEY): p["cls"] for p in pb}
  common = [k for k in ca if k in cb]
  conf = Counter((ca[k], cb[k]) for k in common)
  out["replicate"] = dict(
    n=len(common), class_agreement=float(np.mean([ca[k] == cb[k] for k in common])),
    confusion={f"{a} -> {b}": n for (a, b), n in conf.most_common()},
    class_rates_original=dict(Counter(ca[k] for k in common)), class_rates_replicate=dict(Counter(cb[k] for k in common)),
    walker_harm_agreement=None)
  wa = {tuple(r[k] for k in STATE_KEY): r for r in a_rows if r["controller"] == "walker" and r["filter"] == "off" and r["person"] != "none"}
  wb = {tuple(r[k] for k in STATE_KEY): r for r in b_rows if r["controller"] == "walker" and r["filter"] == "off" and r["person"] != "none"}
  ks = [k for k in wa if k in wb]
  out["replicate"]["walker_harm_agreement"] = float(np.mean([(wa[k]["person_N"] > HARM) == (wb[k]["person_N"] > HARM) for k in ks]))
  out["replicate"]["table_off"] = {r["controller"]: dict(harm=r["person_harm"], fell=r["fell"], damage=r["damage"])
                                   for r in controller_table(b_rows, "off") if r["controller"] in
                                   ("walker", "supervisor", "force_walker_K100", "walker+stop")}
  (R / "s0" / "followup.json").write_text(json.dumps(out, indent=1, default=float))
  print(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
  main()
