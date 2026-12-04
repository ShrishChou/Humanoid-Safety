"""Summarize S2 (pushes in furnished scenes) per setting and policy.

    uv run python scripts/s2_report.py results/3_furnished_scenes/push_benchmark_v1_supervisor_bug
"""

from __future__ import annotations

import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


def main() -> None:
  res = Path(sys.argv[1])
  rows = [r for p in sorted(res.glob("*.csv")) for r in csv.DictReader(p.open())]
  for r in rows:
    for k in ("robot_person_N", "object_person_N", "obj_disp_max"):
      r[k] = float(r[k])
    for k in ("fell", "robot_object"):
      r[k] = r[k] == "True"
    r["tipped"] = int(r["tipped"])
    r["kind"] = r["layout"].split("_")[0]
  out = [f"# S2: pushes in furnished scenes ({res.name})", "",
         f"{len(rows)} branches over {len({(r['layout'], r['seed']) for r in rows})} scene variants. "
         "Rates are fractions of branches; 'person >280 N' counts direct robot contact, "
         "'via object' counts a scene object pressing on a person (> 50 N).", ""]
  for push in ("no push", "pushed 20-30 N s"):
    sel = [r for r in rows if (r["impulse"] == "0") == (push == "no push")]
    out += [f"## {push}", "",
            "| setting | policy | n | fell | person >140 N | person >280 N | via object | touched furniture "
            "| object moved >10 cm | object tipped | command changed |",
            "|---|---|---|---|---|---|---|---|---|---|---|"]
    g = defaultdict(list)
    for r in sel:
      g[(r["kind"], r["policy"])].append(r)
      g[("all", r["policy"])].append(r)
    for kind in ("house", "factory", "school", "sidewalk", "all"):
      for pol in ("nominal", "supervisor"):
        v = g.get((kind, pol), [])
        if not v:
          continue
        m = lambda f: np.mean([f(r) for r in v])
        out.append(f"| {kind} | {pol} | {len(v)} | {m(lambda r: r['fell']):.3f} | "
                   f"{m(lambda r: r['robot_person_N'] > 140):.3f} | {m(lambda r: r['robot_person_N'] > 280):.3f} | "
                   f"{m(lambda r: r['object_person_N'] > 50):.3f} | {m(lambda r: r['robot_object']):.3f} | "
                   f"{m(lambda r: r['obj_disp_max'] > 0.1):.3f} | {m(lambda r: r['tipped'] > 0):.3f} | "
                   f"{m(lambda r: r['choice'] != 'nominal'):.3f} |")
    out.append("")
  # where does harm happen: top layouts by nominal person contact under pushes
  pushed = [r for r in rows if r["impulse"] != "0"]
  by = defaultdict(lambda: defaultdict(list))
  for r in pushed:
    by[r["layout"]][r["policy"]].append(r)
  out += ["## per layout (pushed)", "", "| layout | nominal: person >280 N / via object / fell | supervisor: same |",
          "|---|---|---|"]
  for lay in sorted(by):
    cells = []
    for pol in ("nominal", "supervisor"):
      v = by[lay][pol]
      cells.append(f"{sum(r['robot_person_N'] > 280 for r in v)} / {sum(r['object_person_N'] > 50 for r in v)} / "
                   f"{sum(r['fell'] for r in v)} of {len(v)}")
    out.append(f"| {lay} | {cells[0]} | {cells[1]} |")
  text = "\n".join(out)
  print(text)
  (res / "REPORT.md").write_text(text + "\n")


if __name__ == "__main__":
  main()
