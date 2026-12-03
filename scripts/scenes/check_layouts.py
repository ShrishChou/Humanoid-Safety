"""Report objects that overlap at spawn (before any physics) for every layout x seed. No rendering.

    uv run python scripts/scenes/check_layouts.py [--seeds 0 1 2] [--layouts ...]
"""
from __future__ import annotations

import argparse
import collections

import mujoco

from hsafe.model import ASSET_DIR, build_model
from hsafe.scenes import LAYOUTS, make_scene


def owner(m, g):
  b = m.geom_bodyid[g]
  while m.body_parentid[b] > 0:
    b = m.body_parentid[b]
  return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) \
    or f"geom{g}"


def overlaps(name: str, seed: int, tol: float = 0.005) -> dict:
  sc = make_scene(name, seed)
  m = build_model(sc.add_to, scene_dir=ASSET_DIR / "g1fm_flat")
  d = mujoco.MjData(m)
  mujoco.mj_forward(m, d)
  worst = collections.defaultdict(float)
  for i in range(d.ncon):
    c = d.contact[i]
    a, b = owner(m, c.geom1), owner(m, c.geom2)
    if c.dist < -tol and a != b and "terrain" not in (a + b) and "robot" not in (a + b):
      k = tuple(sorted((a, b)))
      worst[k] = min(worst[k], c.dist)
  return dict(worst)


if __name__ == "__main__":
  ap = argparse.ArgumentParser()
  ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
  ap.add_argument("--layouts", nargs="*")
  a = ap.parse_args()
  bad = 0
  for n in a.layouts or LAYOUTS:
    for s in a.seeds:
      ov = overlaps(n, s)
      bad += bool(ov)
      print(f"{n} seed{s}: " + ("ok" if not ov else "; ".join(f"{x}~{y} {v:.3f}" for (x, y), v in ov.items())))
  print("layouts with overlaps:", bad)
