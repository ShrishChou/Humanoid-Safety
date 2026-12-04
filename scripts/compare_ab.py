"""Walker A (person-aware motor policy) vs walker B (torso-load walker + oracle command supervisor).

Same 48 pushed states (side x impulse x onset) and person placements as E1. For each person distance L:
  torso-load nominal   E1, command unchanged
  B: best constant     E1, best of the 7-10 constant commands (oracle choice)
  B: best sequence     E2 searched command sequence where nominal touched, else nominal (oracle)
  A: nominal           walker A, command unchanged (it sees the person from push onset)
Reports contact rate, falls, and median peak force over states with contact.

    uv run python scripts/compare_ab.py results/2_person_avoidance/e1_redirection/torso_load results/2_person_avoidance/e2_sequence_search/torso_load results/2_person_avoidance/e1_redirection/person_aware
"""

from __future__ import annotations

import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


def rows(p: Path) -> list[dict]:
  return [r for f in sorted((p / "shards").glob("*.csv")) for r in csv.DictReader(f.open())]


def score(r: dict) -> tuple:
  return (r["fell"] == "True", r["person_contact"] == "True", float(r["person_peak_N"]))


def main() -> None:
  e1b, e2b, e1a = (Path(p) for p in sys.argv[1:4])
  B = defaultdict(dict)
  for r in rows(e1b):
    B[(r["side"], r["impulse"], r["onset_k"], r["delay"], r["person"])][r["cmd"]] = r
  E2 = {(r["side"], r["impulse"], r["onset_k"], r["delay"], r["person"]): r for r in rows(e2b)}
  A = defaultdict(dict)
  for r in rows(e1a):
    A[(r["side"], r["impulse"], r["onset_k"], r["delay"], r["person"])][r["cmd"]] = r
  out = [f"# Walker A ({e1a.name}) vs walker B (torso-load + oracle supervisor)", "",
         "Each cell: person touched / fell, over 48 pushed states; median peak force when touched.", ""]
  for delay in ("0", "5"):
    out += [f"## supervisor command latency {int(delay) * 20} ms (walker A has no supervisor)", "",
            "| person at L | torso-load nominal | B: best constant command | B: best command sequence | A: nominal |",
            "|---|---|---|---|---|"]
    for L in ("0.5", "0.8", "1.1", "1.5", "2.0"):
      keys = [k for k in B if k[3] == delay and k[4] == L]
      cells = {"nom": [], "const": [], "seq": [], "A": []}
      for k in keys:
        nom = B[k]["nominal"]
        cells["nom"].append(score(nom))
        best = min(B[k].values(), key=lambda r: (score(r), r["cmd"] != "nominal"))
        cells["const"].append(score(best))
        if k in E2:
          e = E2[k]
          seq = (e["best_fell"] == "True", e["best_person_contact"] == "True", float(e["best_person_peak_N"]))
          cells["seq"].append(min(seq, score(best)))
        else:
          cells["seq"].append(score(best))
        if k in A:
          cells["A"].append(score(A[k]["nominal"]))

      def fmt(v):
        if not v:
          return "–"
        touch = [x for x in v if x[1]]
        pk = f", {np.median([x[2] for x in touch]):.0f} N" if touch else ""
        return f"{len(touch)} / {sum(x[0] for x in v)}{pk}"
      out.append(f"| {L} m | {fmt(cells['nom'])} | {fmt(cells['const'])} | "
                 f"{fmt(cells['seq']) if L in ('0.8', '1.1') else fmt(cells['const'])} | {fmt(cells['A'])} |")
    out.append("")
  out.append("B's sequence search ran only for L = 0.8 and 1.1 m; elsewhere B uses its best constant command.")
  text = "\n".join(out)
  print(text)
  (e1a / "COMPARE_AB.md").write_text(text + "\n")


if __name__ == "__main__":
  main()
