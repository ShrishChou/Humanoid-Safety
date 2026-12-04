"""Film S2 cases side by side (nominal | learned supervisor) from the same pushed state.

Picks, from results/3_furnished_scenes/push_benchmark: the worst direct person contact per layout, every layout's worst
object-mediated contact, and curb/wall falls (nominal), then replays both policies deterministically.

    MUJOCO_GL=egl uv run python scripts/s2_render.py --walker <onnx> --model results/2_person_avoidance/supervisor/model
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s2_scenes import SPEED, Watch, route_cmd, walk  # noqa: E402

from hsafe.scenes import make_scene  # noqa: E402
from hsafe.sim import G1Sim, Push  # noqa: E402
from hsafe.supervisor import DECISION_TICKS, Supervisor, candidates, features, heading  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402

W, H = 640, 480


def pick_cases(res: Path, per_layout: int = 1) -> list[dict]:
  rows = [r for p in sorted(res.glob("*.csv")) for r in csv.DictReader(p.open())
          if r["policy"] == "nominal" and r["impulse"] != "0"]
  out, seen = [], set()

  def add(r, why):
    k = (r["layout"], r["seed"], r["t_walk"], r["side"], r["impulse"], r["onset_k"])
    if k not in seen:
      seen.add(k)
      out.append({**r, "why": why})
  layouts = sorted({r["layout"] for r in rows})
  for lay in layouts:
    v = [r for r in rows if r["layout"] == lay]
    for r in sorted(v, key=lambda r: -float(r["robot_person_N"]))[:per_layout]:
      if float(r["robot_person_N"]) > 280:
        add(r, "person_hit")
    for r in sorted(v, key=lambda r: -float(r["object_person_N"]))[:1]:
      if float(r["object_person_N"]) > 50:
        add(r, "object_into_person")
    for r in [r for r in v if r["fell"] == "True"][:1]:
      add(r, "fall")
  return out


def replay(walker, sup, case, cam_side: float):
  scene = make_scene(case["layout"], int(case["seed"]))
  sim = G1Sim(walker, scene_edit=scene.add_to)
  sim.m.vis.global_.offwidth, sim.m.vis.global_.offheight = W, H
  w = Watch(sim)
  sim.run(1.5)
  walk(sim, float(case["t_walk"]))
  walk(sim, int(case["onset_k"]) * sim.ctrl_dt)
  snap = sim.snapshot()
  side, F = int(case["side"]), float(case["impulse"]) / 0.1
  r = mujoco.Renderer(sim.m, H, W)
  films = {}
  for policy in ("nominal", "supervisor"):
    sim.restore(snap)
    yaw, R, p = heading(sim)
    sim.pushes.append(Push(sim.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0), "torso_link",
                           (0.0, 0.0, 0.25)))
    choice, frames = "nominal", []
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation, cam.azimuth = 3.6, -50, 0.0      # behind and above, looking down the route
    for k in range(int(round(3.0 / sim.ctrl_dt))):
      if choice == "nominal":
        sim.command(route_cmd(sim))
      if k == DECISION_TICKS and policy == "supervisor":
        f, s = features(sim, SPEED, w.nearest_person())
        choice = sup.choose(f)
        if choice != "nominal":
          c = candidates(SPEED, s)[choice]
          sim.command(c[0] if len(c) == 2 else c)
          if len(c) == 2:
            sim.exec.hands = np.asarray(c[1], float)
      rec = sim.step()
      cam.lookat[:] = [p[0] + 0.3, p[1], 0.8]
      r.update_scene(sim.d, cam)
      frames.append(r.render().copy())
      if sim.fallen(rec) and k > 40:
        break
    films[policy] = (frames, choice)
  r.close()
  return films


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--model", default="results/2_person_avoidance/supervisor/model")
  ap.add_argument("--res", default="results/3_furnished_scenes/push_benchmark")
  ap.add_argument("--out", default="results/3_furnished_scenes/push_benchmark/videos")
  a = ap.parse_args()
  walker = OnnxWalker(Path(a.walker))
  sup = Supervisor.load(Path(a.model))
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  cases = pick_cases(Path(a.res))
  for c in cases:
    films = replay(walker, sup, c, cam_side=1.0 if int(c["side"]) > 0 else -1.0)
    (fa, ca), (fb, cb) = films["nominal"], films["supervisor"]
    n = max(len(fa), len(fb))
    fa += [fa[-1]] * (n - len(fa))
    fb += [fb[-1]] * (n - len(fb))
    name = f"{c['why']}_{c['layout']}_s{c['seed']}_t{float(c['t_walk']):.0f}_{'L' if int(c['side']) > 0 else 'R'}" \
           f"{c['impulse']}_o{c['onset_k']}_sup-{cb}.mp4"
    imageio.mimwrite(out / name, [np.concatenate([x, y], 1) for x, y in zip(fa, fb)], fps=50, quality=8)
    print("wrote", name, flush=True)


if __name__ == "__main__":
  main()
