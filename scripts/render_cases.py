"""Render matched sweep cases (fall vs survive at the same state) to mp4. Needs EGL (GPU node).

Each case is regenerated exactly from its sweep row (hsafe.sweep.replay_trial), so nothing but the
row is stored. A red arrow is drawn on the pushed body while the push is active.

    MUJOCO_GL=egl uv run python scripts/render_cases.py --cases results/1_walker_baselines/sumo/push_map/video_cases.csv
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np

from hsafe.sweep import replay_trial
from hsafe.walker import OnnxWalker


def name(row: dict) -> str:
  if row["kind"] == "push":
    return (f"push_v{float(row['speed']):.1f}_{row['point']}_d{int(float(row['dir_deg']))}"
            f"_k{int(float(row['onset_k']))}_{row['support']}_imp{int(float(row['impulse']))}_{row['tag']}")
  return f"slip_v{float(row['speed']):.1f}_mu{float(row['mu']):g}_a{float(row['ahead']):.2f}_{row['tag']}"


def render(sim, path: Path, w=640, h=480, slow=1.0) -> None:
  m = sim.m
  d = mujoco.MjData(m)
  r = mujoco.Renderer(m, h, w)
  cam = mujoco.MjvCamera()
  cam.type = mujoco.mjtCamera.mjCAMERA_FREE
  cam.distance, cam.elevation, cam.azimuth = 3.2, -15, 135
  fps = int(round(1 / sim.ctrl_dt / slow))
  frames = []
  push = sim.pushes[0] if sim.pushes else None
  for k, q in enumerate(sim.qpos_trace):
    d.qpos[:] = q
    if sim.patch_geom >= 0:
      mid = m.body_mocapid[m.geom_bodyid[sim.patch_geom]]
      d.mocap_pos[mid] = sim.d.mocap_pos[mid]
    mujoco.mj_forward(m, d)
    cam.lookat[:] = [q[0], q[1], 0.6]
    r.update_scene(d, cam)
    t = (k + 1) * sim.ctrl_dt + (push.t0 if push else 0)
    if push and push.active(push.t0 + k * sim.ctrl_dt):
      b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + push.body)
      p = d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.asarray(push.offset)
      f = np.asarray(push.force) / np.linalg.norm(push.force)
      g = r.scene.geoms[r.scene.ngeom]
      mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                          np.array([1, 0, 0, 1], np.float32))
      mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.02, p - 0.45 * f, p)
      r.scene.ngeom += 1
    del t
    frames.append(r.render())
  imageio.mimwrite(path, frames, fps=fps, macro_block_size=8)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--cases", default="results/1_walker_baselines/sumo/push_map/video_cases.csv")
  ap.add_argument("--out", default=None)
  a = ap.parse_args()
  out = Path(a.out) if a.out else Path(a.cases).parent / "videos"
  out.mkdir(parents=True, exist_ok=True)
  # replay with the walker the sweep ran (recorded in the sweep's manifest)
  man = json.loads((Path(a.cases).parent / "manifest.json").read_text())
  walker = OnnxWalker(Path(man["policy"]))
  with open(a.cases) as f:
    rows = list(csv.DictReader(f))
  for row in rows:
    sim = replay_trial(row, walker)
    p = out / (name(row) + ".mp4")
    render(sim, p)
    print("wrote", p, "fallen:", sim.fallen(), flush=True)


if __name__ == "__main__":
  main()
