"""Summarize E2 (command-sequence search) against E1 (constant commands) for the same walker.

For every state where the nominal command touched the person (or fell):
  constant  E1: some single constant command avoided contact without falling
  sequence  E2: the searched command sequence avoided contact without falling
  and, where contact stayed, how much the best sequence lowered the peak force vs. nominal.

    uv run python scripts/e2_report.py results/2_person_avoidance/e2_sequence_search/torso_load results/2_person_avoidance/e1_redirection/torso_load
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np


def rows(p: Path) -> list[dict]:
  return [r for f in sorted((p / "shards").glob("*.csv")) for r in csv.DictReader(f.open())]


def main() -> None:
  e2, e1 = Path(sys.argv[1]), Path(sys.argv[2])
  nom = {(r["side"], r["impulse"], r["onset_k"], r["person"], r["delay"]): float(r["person_peak_N"])
         for r in rows(e1) if r["cmd"] == "nominal"}
  R = rows(e2)
  out = [f"# E2 command-sequence ceiling ({e2.name})", "",
         f"{len(R)} states where the nominal command touched the person (or fell); "
         "search: 4 piecewise-constant twist segments (3 x 0.3 s, then held) within the training command "
         "ranges, plus a hand-tuck choice; cross-entropy method, up to 240 rollouts per state.", "",
         "| person at L | command change | states | avoided by a constant command (E1) | avoided by a sequence (E2) "
         "| still touches | median peak force when touching: nominal → best (N) |",
         "|---|---|---|---|---|---|---|"]
  for L in ("0.8", "1.1"):
    for delay in ("0", "5"):
      sel = [r for r in R if r["person"] == L and r["delay"] == delay]
      if not sel:
        continue
      ok = [r for r in sel if r["best_fell"] == "False" and r["best_person_contact"] == "False"]
      touch = [r for r in sel if r["best_person_contact"] == "True"]
      c1 = sum(r["e1_constant_ok"] == "True" for r in sel)
      pk_nom = [nom[(r["side"], r["impulse"], r["onset_k"], r["person"], r["delay"])] for r in touch]
      pk_best = [float(r["best_person_peak_N"]) for r in touch]
      f = (f"{np.median(pk_nom):.0f} → {np.median(pk_best):.0f}" if touch else "–")
      out.append(f"| {L} m | {int(delay) * 20} ms | {len(sel)} | {c1} | {len(ok)} | {len(touch)} | {f} |")
  fell = sum(r["best_fell"] == "True" for r in R)
  tucked = sum(r["best_hands_tucked"] == "True" for r in R
               if r["best_person_contact"] == "False" and r["best_fell"] == "False")
  out += ["", f"- best sequence falls in {fell}/{len(R)} states",
          f"- hands tucked in {tucked} of the avoided cases",
          f"- rollouts used: median {np.median([int(r['rollouts']) for r in R]):.0f}"]
  text = "\n".join(out)
  print(text)
  (e2 / "REPORT.md").write_text(text + "\n")


if __name__ == "__main__":
  main()
