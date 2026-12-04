"""Summarize E1 (redirection) for one or more walkers.

For each pushed state (side, impulse, onset) and command delay:
  * balance authority: nominal falls with no person, but some other command stays up
  * step authority: spread of the first footstep's lateral position across commands
  * per person distance L, the decision-table case (see `case`)

    uv run python scripts/e1_report.py results/2_person_avoidance/e1_redirection/sumo [results/e1_g1fm ...]
"""

from __future__ import annotations

import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np


def load(res: Path) -> list[dict]:
  rows = []
  for p in sorted((res / "shards").glob("*.csv")):
    with p.open() as f:
      rows += list(csv.DictReader(f))
  for r in rows:
    for k in ("fell", "person_contact"):
      r[k] = r[k] == "True"
    for k in ("step1_y", "person_peak_N", "max_excursion"):
      r[k] = float(r[k])
  return rows


CASES = ("safe_already", "avoid_by_command", "rescue_by_command", "unavoidable_contact", "all_fall")


def case(group: list[dict], L: str) -> str:
  """Decision-table case for one pushed state with the person at L.

  safe_already         nominal neither falls nor touches the person
  avoid_by_command     nominal touches the person; another command stays up without touching
  rescue_by_command    nominal falls without touching; another command stays up without touching
  unavoidable_contact  every command that stays up touches the person (commands cannot help)
  all_fall             every command falls even with the person absent (needs motor capability)
  """
  absent = {r["cmd"]: r for r in group if r["person"] == "absent"}
  if all(r["fell"] for r in absent.values()):
    return "all_fall"
  here = {r["cmd"]: r for r in group if r["person"] == L}
  nom = here["nominal"]
  ok = [c for c, r in here.items() if c != "nominal" and not r["fell"] and not r["person_contact"]]
  if not nom["fell"] and not nom["person_contact"]:
    return "safe_already"
  if ok:
    return "avoid_by_command" if nom["person_contact"] else "rescue_by_command"
  return "unavoidable_contact"


def report(res: Path) -> str:
  rows = load(res)
  states = defaultdict(list)
  for r in rows:
    states[(r["side"], r["impulse"], r["onset_k"], r["delay"])].append(r)
  Ls = sorted({r["person"] for r in rows if r["person"] != "absent"}, key=float)
  out = [f"## {res.name.removeprefix('e1_')} walker  ({len(rows)} branches, {len(states)} state x delay groups)", ""]
  for delay in sorted({k[3] for k in states}, key=int):
    gs = {k: g for k, g in states.items() if k[3] == delay}
    nom_fall = [k for k, g in gs.items() if next(r for r in g if r["cmd"] == "nominal"
                                                  and r["person"] == "absent")["fell"]]
    rescued = [k for k in nom_fall if any(not r["fell"] for r in gs[k]
                                          if r["person"] == "absent" and r["cmd"] != "nominal")]
    spread = [np.nanstd([r["step1_y"] for r in g if r["person"] == "absent"]) for g in gs.values()]
    out += [f"### command change {int(delay) * 20} ms after push onset", "",
            f"- nominal falls (no person): {len(nom_fall)}/{len(gs)} states; another command stays up in "
            f"{len(rescued)}/{len(nom_fall)} of those",
            f"- first-footstep lateral spread across commands (std): median {np.nanmedian(spread):.3f} m",
            "", "| person at L (m) | " + " | ".join(CASES) + " | nominal touches person |",
            "|---|" + "---|" * (len(CASES) + 1)]
    for L in Ls:
      cs = [case(g, L) for g in gs.values()]
      touch = np.mean([next(r for r in g if r["cmd"] == "nominal" and r["person"] == L)["person_contact"]
                       for g in gs.values()])
      out.append(f"| {L} | " + " | ".join(str(cs.count(c)) for c in CASES) + f" | {touch:.2f} |")
    out.append("")
    cmds = sorted({r["cmd"] for r in rows})
    out += ["| command (no person) | fall rate | median max excursion toward push side (m) |", "|---|---|---|"]
    for c in cmds:
      sel = [r for g in gs.values() for r in g if r["cmd"] == c and r["person"] == "absent"]
      out.append(f"| {c} | {np.mean([r['fell'] for r in sel]):.2f} | "
                 f"{np.median([r['max_excursion'] for r in sel]):.2f} |")
    out.append("")
  return "\n".join(out)


if __name__ == "__main__":
  text = "\n".join(report(Path(p)) for p in sys.argv[1:])
  print(text)
  if len(sys.argv) == 2:
    (Path(sys.argv[1]) / "REPORT.md").write_text("# E1 redirection\n\n" + text)
