"""Evaluate the learned supervisor on the E1 benchmark states (100 ms decision latency).

Re-creates E1's 48 pushed states and person placements exactly, lets the supervisor choose a command
from decision-time features, simulates it, and compares with E1's nominal and oracle (best constant
command, picked with hindsight) at the same latency.

    uv run python scripts/s1_eval_e1.py --walker <onnx> --model results/2_person_avoidance/supervisor/model/outcome_net.pt \
        --e1 results/2_person_avoidance/e1_redirection/torso_load --out results/2_person_avoidance/supervisor/eval
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from hsafe.redirect import PersonProxy, _heading_frame, place_person, person_contact
from hsafe.sim import G1Sim, Push
from hsafe.supervisor import DECISION_TICKS, Supervisor, candidates, features, person_geom, rollout
from hsafe.walker import OnnxWalker

SPEED, AHEAD, HORIZON = 0.6, 0.4, 3.0
IMPULSES, ONSETS = (15, 20, 25, 30), range(0, 24, 4)
PERSON_L = (None, 0.5, 0.8, 1.1, 1.5, 2.0)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--model", required=True)
  ap.add_argument("--e1", required=True)
  ap.add_argument("--out", required=True)
  ap.add_argument("--margin", type=float, default=50.0)
  a = ap.parse_args()
  sup = Supervisor.load(Path(a.model), margin_N=a.margin)
  walker = OnnxWalker(Path(a.walker))
  sim = G1Sim(walker, scene_edit=PersonProxy().add_to)
  gid = person_geom(sim)
  sim.run(1.5)
  sim.command((SPEED, 0, 0))
  sim.run(3.0)
  base = sim.snapshot()
  horizon = int(round(HORIZON / sim.ctrl_dt)) - DECISION_TICKS
  rows = []
  for side, imp, k in itertools.product((+1, -1), IMPULSES, ONSETS):
    sim.restore(base)
    for _ in range(k):
      sim.step()
    snap0 = sim.snapshot()
    yaw, R, p0 = _heading_frame(sim)
    F = imp / 0.1
    push = Push(sim.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0), "torso_link", (0.0, 0.0, 0.25))
    for L in PERSON_L:
      sim.restore(snap0)
      xy = None if L is None else tuple(p0 + R @ np.array([AHEAD, side * L]))
      place_person(sim, xy)
      sim.pushes.append(push)
      pre = 0.0
      for _ in range(DECISION_TICKS):
        sim.step()
        sim._person_gid = gid
        pre = max(pre, person_contact(sim))
      f, side_est = features(sim, SPEED, xy)
      choice = sup.choose(f)
      r = rollout(sim, sim.snapshot(), candidates(SPEED, side_est)[choice], horizon, gid)
      rows.append({"side": side, "impulse": imp, "onset_k": k, "person": "absent" if L is None else f"{L:.1f}",
                   "choice": choice, "side_est": side_est, "fell": r["fell"], "peak_N": max(pre, r["peak_N"])})
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  with (out / "e1_supervisor.csv").open("w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
  # compare with E1 nominal / oracle at delay 5
  e1 = [r for p in sorted(Path(a.e1, "shards").glob("*.csv")) for r in csv.DictReader(p.open()) if r["delay"] == "5"]
  by = defaultdict(dict)
  for r in e1:
    by[(int(r["side"]), int(r["impulse"]), int(r["onset_k"]), r["person"])][r["cmd"]] = \
        (r["fell"] == "True", float(r["person_peak_N"]))
  lines = ["| person at | nominal | learned supervisor | oracle (best constant) | supervisor changed command |",
           "|---|---|---|---|---|"]
  summary = {}
  for L in ("absent", "0.5", "0.8", "1.1", "1.5", "2.0"):
    sel = [r for r in rows if r["person"] == L]
    nom = [by[(r["side"], r["impulse"], r["onset_k"], L)]["nominal"] for r in sel]
    orc = [min(by[(r["side"], r["impulse"], r["onset_k"], L)].values(), key=lambda v: (v[0], v[1])) for r in sel]
    sv = [(r["fell"], r["peak_N"]) for r in sel]

    def cnt(v):
      return f"{sum(f or p > 140 for f, p in v)} / {sum(f or p > 280 for f, p in v)} / {sum(f for f, _ in v)}"
    lines.append(f"| {L} | {cnt(nom)} | {cnt(sv)} | {cnt(orc)} | {sum(r['choice'] != 'nominal' for r in sel)} |")
    summary[L] = {"nominal": cnt(nom), "supervisor": cnt(sv), "oracle": cnt(orc)}
  text = ("# Learned supervisor on the E1 benchmark (100 ms latency)\n\n"
          "Cells: states (of 48) with peak force > 140 N or a fall / > 280 N or a fall / falls.\n\n"
          + "\n".join(lines) + "\n")
  print(text)
  (out / "REPORT_E1.md").write_text(text)
  (out / "summary.json").write_text(json.dumps(summary, indent=1))


if __name__ == "__main__":
  main()
