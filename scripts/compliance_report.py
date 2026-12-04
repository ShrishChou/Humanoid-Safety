"""Summarize compliance benchmark rows (safety order: people, robot, compliance/task).

    python scripts/compliance_report.py results/5_safe_control_system/compliance_stage1/*
"""
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


def summarize(d: Path) -> str:
  rows = json.loads((d / "rows.json").read_text())
  out = [f"## {d.name} ({len(rows)} scenarios)", "",
         "| group | person >140 N | damage | went down | impact peak (median) | offset err (m) | give ref / actual (m) | action rate (legs/waist/arms) | supported | object moved (m) |",
         "|---|---|---|---|---|---|---|---|---|---|"]
  groups = defaultdict(list)
  for r in rows:
    groups[f"K={r['K']:.0f}"].append(r)
    groups[r["disturbance"]].append(r)
    groups["all"].append(r)
  for g in ["all", "K=0", "K=100", "K=300", "impulse20", "impulse35", "push60", "push120", "handpull40"]:
    v = groups.get(g, [])
    if not v:
      continue
    m = lambda k: np.mean([x[k] for x in v])
    split = lambda v: (f" ({np.mean([x['rate_legs'] for x in v]):.2f}/{np.mean([x['rate_waist'] for x in v]):.2f}/"
                       f"{np.mean([x['rate_arms'] for x in v]):.2f})") if "rate_arms" in v[0] else ""
    mv = [x["object_moved_m"] for x in v if x.get("object_moved_m") is not None and x["obj"] >= 1]
    out.append(f"| {g} | {np.mean([x['person_N'] > 140 for x in v]):.2f} | {m('damage'):.2f} | {m('down'):.2f} | "
               f"{np.median([x['impact_peak'] for x in v]):.0f} | {m('offset_err_m'):.3f} | {m('peak_ref_m'):.2f} / {m('peak_act_m'):.2f} | "
               f"{m('action_rate'):.3f}{split(v)} | {m('supported'):.2f} | {np.mean(mv) if mv else float('nan'):.2f} |")
  return "\n".join(out)


if __name__ == "__main__":
  text = "\n\n".join(summarize(Path(p)) for p in sys.argv[1:])
  print(text)
