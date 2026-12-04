"""Film the same pushed scene state with several walkers side by side (no supervisor, route following).

    MUJOCO_GL=egl uv run python scripts/compare_walkers_video.py --layout house_hallway --seed 0 \
        --t-walk 2 --side 1 --impulse 30 --onset 0 \
        --walkers original=<onnx> calm-r=<onnx> calm-rf=<onnx> --out results/4_smooth_motion/filters_and_calm_walkers/videos
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s2_scenes import route_cmd, walk  # noqa: E402

from hsafe.scenes import make_scene  # noqa: E402
from hsafe.sim import G1Sim, Push  # noqa: E402
from hsafe.supervisor import heading  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402

W, H = 480, 400


def film(walker_path: Path, a) -> list[np.ndarray]:
  sim = G1Sim(OnnxWalker(walker_path), scene_edit=make_scene(a.layout, a.seed).add_to)
  sim.run(1.5)
  walk(sim, a.t_walk)
  walk(sim, a.onset * sim.ctrl_dt)
  yaw, R, p = heading(sim)
  F = a.impulse / 0.1
  sim.pushes.append(Push(sim.t, 0.1, (-np.sin(yaw) * a.side * F, np.cos(yaw) * a.side * F, 0.0), "torso_link",
                         (0.0, 0.0, 0.25)))
  r = mujoco.Renderer(sim.m, H, W)
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.4, -45, 0.0
  frames = []
  for k in range(int(round(a.seconds / sim.ctrl_dt))):
    sim.command(route_cmd(sim))
    sim.step()
    cam.lookat[:] = [p[0] + 0.4, p[1], 0.7]
    r.update_scene(sim.d, cam)
    frames.append(r.render().copy())
  r.close()
  return frames


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--layout", required=True)
  ap.add_argument("--seed", type=int, default=0)
  ap.add_argument("--t-walk", type=float, required=True)
  ap.add_argument("--side", type=int, required=True)
  ap.add_argument("--impulse", type=float, required=True)
  ap.add_argument("--onset", type=int, default=0)
  ap.add_argument("--seconds", type=float, default=3.0)
  ap.add_argument("--walkers", nargs="+", required=True, help="label=path.onnx")
  ap.add_argument("--out", default="results/4_smooth_motion/filters_and_calm_walkers/videos")
  a = ap.parse_args()
  labels, films = [], []
  for spec in a.walkers:
    lab, path = spec.split("=", 1)
    labels.append(lab)
    films.append(film(Path(path), a))
  n = max(len(f) for f in films)
  films = [f + [f[-1]] * (n - len(f)) for f in films]
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  name = f"{a.layout}_s{a.seed}_t{a.t_walk:.0f}_{'L' if a.side > 0 else 'R'}{a.impulse:.0f}_o{a.onset}_" \
         + "-vs-".join(labels) + ".mp4"
  frames = []
  for k in range(n):
    tiles = []
    for lab, f in zip(labels, films):
      im = Image.fromarray(f[k])
      d = ImageDraw.Draw(im)
      d.rectangle([0, 0, 10 + 8 * len(lab), 22], fill=(0, 0, 0))
      d.text((5, 5), lab, fill=(255, 255, 255))
      tiles.append(np.asarray(im))
    frames.append(np.concatenate(tiles, 1))
  imageio.mimwrite(out / name, frames, fps=50, quality=8)
  print("wrote", out / name)


if __name__ == "__main__":
  main()
