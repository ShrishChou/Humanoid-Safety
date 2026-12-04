"""Session 3 check: does deliberate palm support on a wall change the outcome of a push?

Paired branches from the same state and push (standing or walking, push toward the wall at chest):
  nominal_nowall   walker only, no wall
  nominal_wall     walker only, wall present (passive contact)
  brace_wall       debug brace on push onset (privileged onset, zero delay), wall present
  brace_nowall     same brace motion, no wall (control: the motion alone is not what helps)

Reports fall/upright at 3 s, sustained palm normal force, peak palm force, and which robot links
touched the wall.

    uv run python scripts/m3b_wall_brace.py [--speed 0.0] [--wall 0.55]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from hsafe.brace import DebugBrace, Wall
from hsafe.sim import G1Sim, Push

IMPULSES = (10, 15, 20, 25, 30, 40, 50)


def trial(speed: float, wall_y: float, imp: float, with_wall: bool, brace: bool,
          delay_ticks: int = 0, horizon: float = 3.0, legs: str = "walker") -> dict:
  wall = Wall(face_y=wall_y)
  sim = G1Sim(scene_edit=wall.add_to if with_wall else None)
  if not with_wall:
    # brace still needs a wall geometry to aim at: add an identical non-colliding ghost
    def ghost(spec):
      wall.add_to(spec)
      g = spec.geom(wall.name)
      g.contype = g.conaffinity = 0
      g.rgba = [0, 0, 0, 0]
    sim = G1Sim(scene_edit=ghost)
  sim.run(1.5)
  if speed:
    sim.command((speed, 0, 0))
    sim.run(2.0)
  t0 = sim.t
  F = imp / 0.1
  sim.pushes.append(Push(t0, 0.1, (0.0, F, 0.0), "torso_link", (0.0, 0.0, 0.25)))
  br = DebugBrace(sim, wall, legs=legs)
  sim.recovery = br
  pf, links = [], set()
  fall = None
  for k in range(int(horizon / sim.ctrl_dt)):
    if brace and k == delay_ticks:
      sim.exec.interrupt(sim.t, "push(privileged)")
    rec = sim.step()
    pf.append(br.palm_force())
    links.update(br.robot_wall_contacts())
    fall = fall or sim.fallen(rec)
    if fall:
      break
  pf = np.array(pf)
  return {"speed": speed, "impulse": imp, "wall": with_wall, "brace": brace, "fell": fall,
          "tilt_end": sim.log[-1]["tilt"], "palm_peak_N": float(pf.max()),
          "palm_sustained_N": float(np.median(pf[len(pf) // 2:])) if len(pf) > 10 else 0.0,
          "wall_links": sorted(links)}


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--speed", type=float, default=0.0)
  ap.add_argument("--wall", type=float, default=0.55, help="wall face y (m), robot at y=0")
  ap.add_argument("--legs", default="walker", choices=("walker", "hold"))
  ap.add_argument("--out", default="results/1_walker_baselines/sumo/wall_contact")
  a = ap.parse_args()
  rows = []
  for imp in IMPULSES:
    for with_wall, brace, tag in ((False, False, "nominal_nowall"), (True, False, "nominal_wall"),
                                  (True, True, "brace_wall"), (False, True, "brace_nowall")):
      r = trial(a.speed, a.wall, imp, with_wall, brace, legs=a.legs)
      r["branch"] = tag
      rows.append(r)
      print(f"imp={imp:3d} {tag:15s} fell={str(r['fell']):22s} tilt_end={r['tilt_end']:5.1f} "
            f"palm peak={r['palm_peak_N']:6.1f}N sustained={r['palm_sustained_N']:6.1f}N "
            f"wall_links={r['wall_links']}", flush=True)
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  (out / f"wall_brace_v{a.speed:.1f}_y{a.wall:.2f}_{a.legs}.json").write_text(json.dumps(rows, indent=1, default=str))


if __name__ == "__main__":
  main()
