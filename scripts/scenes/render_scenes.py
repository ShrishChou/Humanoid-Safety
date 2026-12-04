"""Render pictures of every scene layout x seed, after a physics check.

For each scene: build it around the walker, let the walker stand for 1.5 s so loose objects settle,
then record which objects moved (> 3 cm), any robot fall, and penetrations. Pictures (PNG):
  overview   oblique view from behind the robot's start
  top        orthographic plan view with the route (y = 0, x 0..6) marked
  robot_eye  head-height view along the route
  side       low oblique from the route's left side
plus results/3_furnished_scenes/gallery/contact_sheet_<kind>.png and results/3_furnished_scenes/gallery/qa.json.

    MUJOCO_GL=egl uv run python scripts/scenes/render_scenes.py --walker <onnx> [--seeds 0 1 2]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from hsafe.scenes import LAYOUTS, make_scene
from hsafe.sim import G1Sim
from hsafe.walker import OnnxWalker

W, H = 1600, 900


def with_route_and_eye(scene):
  def edit(spec: mujoco.MjSpec) -> None:
    scene.add_to(spec)
    for k in range(12):                          # dashed route marker, visual only
      g = spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0.25 + 0.5 * k, 0, 0.002],
                                  size=[0.15, 0.02, 0.001], rgba=[0.1, 0.7, 0.95, 0.9])
      g.contype = g.conaffinity = 0
    f = np.array([np.cos(np.deg2rad(12)), 0, -np.sin(np.deg2rad(12))])
    z = -f
    x = np.array([0.0, -1.0, 0.0])
    y = np.cross(z, x)
    spec.worldbody.add_camera(name="robot_eye", pos=[0.25, 0, 1.3], xyaxes=[*x, *y], fovy=75)
  return edit


def render_views(sim: G1Sim, scene) -> dict[str, np.ndarray]:
  m, d = sim.m, sim.d
  x0, x1, y0, y1 = scene.extent
  cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
  span = max(x1 - x0, y1 - y0)
  r = mujoco.Renderer(m, H, W)
  opt = mujoco.MjvOption()
  out = {}
  views = {
    "overview": dict(lookat=[cx, cy, 0.4], distance=0.95 * span, azimuth=25, elevation=scene.cam_elevation),
    "side": dict(lookat=[cx, cy, 0.6], distance=0.75 * span, azimuth=70, elevation=-18),
  }
  for name, v in views.items():
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = v["lookat"], v["distance"], v["azimuth"], v["elevation"]
    r.update_scene(d, cam, opt)
    out[name] = r.render().copy()
  # orthographic plan view
  m.vis.global_.orthographic = 1
  fovy = m.vis.global_.fovy
  m.vis.global_.fovy = max(y1 - y0, (x1 - x0) * H / W) * 1.05
  cam = mujoco.MjvCamera()
  cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [cx, cy, 0], 20.0, 90, -90
  r.update_scene(d, cam, opt)
  out["top"] = r.render().copy()
  m.vis.global_.orthographic = 0
  m.vis.global_.fovy = fovy
  r.update_scene(d, "robot_eye", opt)
  out["robot_eye"] = r.render().copy()
  r.close()
  return out


def qa(sim: G1Sim, before: dict) -> dict:
  m, d = sim.m, sim.d
  moved = {}
  for b, p0 in before.items():
    dist = float(np.linalg.norm(d.xpos[b] - p0))
    if dist > 0.03:
      moved[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)] = round(dist, 3)
  pen = min((d.contact[i].dist for i in range(d.ncon)), default=0.0)
  return {"moved": moved, "min_contact_dist": float(pen), "ncon": int(d.ncon)}


def label(img: np.ndarray, text: str) -> Image.Image:
  im = Image.fromarray(img)
  dr = ImageDraw.Draw(im)
  dr.rectangle([0, 0, 12 + 11 * len(text), 34], fill=(0, 0, 0))
  dr.text((8, 8), text, fill=(255, 255, 255))
  return im


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
  ap.add_argument("--layouts", nargs="*")
  ap.add_argument("--out", default="results/3_furnished_scenes/gallery")
  a = ap.parse_args()
  walker = OnnxWalker(Path(a.walker))
  out = Path(a.out)
  qa_path = out / "qa.json"
  report = json.loads(qa_path.read_text()) if qa_path.exists() else {}
  sheets: dict[str, list] = {}
  for name in a.layouts or LAYOUTS:
    for seed in a.seeds:
      scene = make_scene(name, seed)
      sim = G1Sim(walker, scene_edit=with_route_and_eye(scene))
      objs = [b for b in range(sim.m.nbody)
              if (mujoco.mj_id2name(sim.m, mujoco.mjtObj.mjOBJ_BODY, b) or "").startswith("obj")
              and sim.m.body_jntnum[b] and sim.m.body_parentid[b] == 0]
      before = {b: sim.d.xpos[b].copy() for b in objs}
      fell = sim.run(1.5)
      rep = {"fell": fell, **qa(sim, before), "nbody": sim.m.nbody, "ngeom": sim.m.ngeom,
             "objects": [o.asset for o in scene.objects], "people": scene.people}
      report[f"{name}/seed{seed}"] = rep
      imgs = render_views(sim, scene)
      d = out / name
      d.mkdir(parents=True, exist_ok=True)
      for v, img in imgs.items():
        Image.fromarray(img).save(d / f"seed{seed}_{v}.png")
      sheets.setdefault(scene.kind, []).append(label(imgs["overview"], f"{name} seed {seed}"))
      print(f"{name} seed{seed}: fell={fell} moved={rep['moved']} min_dist={rep['min_contact_dist']:.3f} "
            f"ngeom={sim.m.ngeom}", flush=True)
  # contact sheets always from every rendered overview on disk
  sheets = {}
  for name in LAYOUTS:
    for seed in sorted(int(p.stem[4:].split("_")[0]) for p in (out / name).glob("seed*_overview.png")) \
        if (out / name).exists() else []:
      kind = name.split("_")[0]
      img = np.asarray(Image.open(out / name / f"seed{seed}_overview.png"))
      sheets.setdefault(kind, []).append(label(img, f"{name} seed {seed}"))
  for kind, ims in sheets.items():
    cols = 3
    th = [im.resize((W // 2, H // 2)) for im in ims]
    rows = (len(th) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * W // 2, rows * H // 2), "white")
    for i, im in enumerate(th):
      sheet.paste(im, ((i % cols) * W // 2, (i // cols) * H // 2))
    sheet.save(out / f"contact_sheet_{kind}.png")
  (out / "qa.json").write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
  main()
