"""Convert raw scene meshes into MuJoCo-ready assets: assets/scene_objects/<name>/

  vis_<i>.obj + vis_<i>.png   visual parts, one per material (Z-up, metres, bbox centred in x/y,
                              resting on z = 0), textures downscaled to <= 512 px
  hull_<j>.obj                convex collision pieces from CoACD
  meta.json                   parts, colours, extents, hull volume, provenance

    uv run python scripts/scenes/process_assets.py [--only name ...] [--shard i --nshards n]
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import coacd
import numpy as np
import trimesh
from PIL import Image

from hsafe.model import ASSET_DIR
from hsafe.scene_assets import CATALOG

RAW = Path(os.path.expanduser("~/orcd/scratch/hsafe_assets_raw"))
OUT = ASSET_DIR / "scene_objects"
YUP_TO_ZUP = trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])


def load(spec) -> tuple[trimesh.Scene, dict]:
  kind, _, ident = spec.source.partition(":")
  if kind == "polyhaven":
    d = RAW / "polyhaven" / ident
    return trimesh.load(d / f"{ident}.gltf", force="scene"), json.loads((d / "info.json").read_text())
  d = RAW / "objaverse" / ident
  return trimesh.load(d / f"{ident}.glb", force="scene"), json.loads((d / "info.json").read_text())


def write_obj(path: Path, v: np.ndarray, f: np.ndarray, uv: np.ndarray | None) -> None:
  with path.open("w") as fh:
    fh.writelines(f"v {a:.5f} {b:.5f} {c:.5f}\n" for a, b, c in v)
    if uv is not None:
      fh.writelines(f"vt {a:.5f} {b:.5f}\n" for a, b in uv)
      fh.writelines(f"f {a+1}/{a+1} {b+1}/{b+1} {c+1}/{c+1}\n" for a, b, c in f)
    else:
      fh.writelines(f"f {a+1} {b+1} {c+1}\n" for a, b, c in f)


def material_key(g: trimesh.Trimesh):
  m = getattr(g.visual, "material", None)
  return id(m) if m is not None else ("color", tuple(np.asarray(g.visual.main_color[:3]) // 8))


def process(name: str) -> dict:
  spec = CATALOG[name]
  scene, info = load(spec)
  parts = [g.copy() for g in scene.dump() if isinstance(g, trimesh.Trimesh) and len(g.faces)]
  for g in parts:
    g.apply_transform(YUP_TO_ZUP)
  allv = np.vstack([g.vertices for g in parts])
  lo, hi = allv.min(0), allv.max(0)
  ext = hi - lo
  scale, yaw = 1.0, np.deg2rad(spec.yaw_deg)
  pub = info.get("dimensions")                   # Poly Haven publishes true dimensions (mm)
  if spec.size is None and pub and abs(max(pub) / 1000 / ext.max() - 1) > 0.05:
    scale = max(pub) / 1000 / ext.max()          # e.g. glTF authored in cm
  if spec.size is not None:                      # unscaled source: match height, long axis to x
    scale = spec.size[2] / ext[2]
    if (ext[0] - ext[1]) * (spec.size[0] - spec.size[1]) < 0:
      yaw += np.pi / 2
  T = trimesh.transformations.rotation_matrix(yaw, [0, 0, 1]) @ np.diag([scale] * 3 + [1])
  for g in parts:
    g.apply_transform(T)
  allv = np.vstack([g.vertices for g in parts])
  lo, hi = allv.min(0), allv.max(0)
  shift = -np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
  for g in parts:
    g.apply_translation(shift)
  ext = hi - lo

  out = OUT / name
  out.mkdir(parents=True, exist_ok=True)
  for p in out.glob("*"):
    p.unlink()
  # visual parts grouped by material
  groups: dict = {}
  for g in parts:
    groups.setdefault(material_key(g), []).append(g)
  vis = []
  for i, gs in enumerate(groups.values()):
    m = getattr(gs[0].visual, "material", None)
    uvs = [getattr(g.visual, "uv", None) for g in gs]
    has_uv = all(u is not None and len(u) == len(g.vertices) for u, g in zip(uvs, gs))
    tex = getattr(m, "baseColorTexture", None) if m is not None else None
    if tex is None and m is not None:
      tex = getattr(m, "image", None)
    factor = getattr(m, "baseColorFactor", None) if m is not None else None
    rgba = (np.asarray(factor, float) / (255.0 if np.max(factor) > 1 else 1.0)).tolist() if factor is not None \
      else [1, 1, 1, 1]
    if len(rgba) == 3:
      rgba.append(1.0)
    if sum(g.area for g in gs) < 1e-5:            # degenerate part (MuJoCo rejects tiny meshes)
      continue
    v = np.vstack([g.vertices for g in gs])
    offs = np.cumsum([0] + [len(g.vertices) for g in gs[:-1]])
    f = np.vstack([g.faces + o for g, o in zip(gs, offs)])
    entry = {"mesh": f"vis_{i}.obj", "rgba": rgba}
    if tex is not None and has_uv:
      img = tex.convert("RGB")
      img.thumbnail((512, 512))
      img.save(out / f"vis_{i}.png")
      entry["texture"] = f"vis_{i}.png"
      write_obj(out / f"vis_{i}.obj", v, f, np.vstack(uvs))
    else:
      if tex is not None:                        # texture without UVs: use its mean colour
        c = np.asarray(tex.convert("RGB")).reshape(-1, 3).mean(0) / 255
        entry["rgba"] = [*(c * np.asarray(rgba[:3])), rgba[3]]
      elif m is None or factor is None:
        try:
          entry["rgba"] = (np.asarray(gs[0].visual.main_color, float) / 255).tolist()
        except Exception:
          pass
      write_obj(out / f"vis_{i}.obj", v, f, None)
    vis.append(entry)

  # collision: CoACD on the merged mesh (decimated to <= 30k faces first)
  merged = trimesh.util.concatenate([trimesh.Trimesh(g.vertices, g.faces, process=False) for g in parts])
  merged.merge_vertices()
  if len(merged.faces) > 30000:
    merged = merged.simplify_quadric_decimation(face_count=30000)
  hulls = coacd.run_coacd(coacd.Mesh(merged.vertices, merged.faces), threshold=0.06,
                          max_convex_hull=32, preprocess_mode="auto", resolution=2000, seed=0)
  vol = 0.0
  hl = []
  for j, (hv, hf) in enumerate(hulls):
    h = trimesh.Trimesh(hv, hf).convex_hull
    if h.volume < 1e-6:
      continue
    vol += h.volume
    write_obj(out / f"hull_{j}.obj", h.vertices, h.faces, None)
    hl.append({"mesh": f"hull_{j}.obj", "volume": float(h.volume)})
  meta = {"name": name, "source": spec.source, "license": spec.license, "info": info,
          "extents": ext.tolist(), "scale": scale, "visual": vis, "hulls": hl, "hull_volume": vol,
          "faces": int(sum(len(g.faces) for g in parts))}
  (out / "meta.json").write_text(json.dumps(meta, indent=1))
  return meta


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--only", nargs="*")
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  a = ap.parse_args()
  coacd.set_log_level("error")
  names = a.only or [n for n, s in CATALOG.items() if s.source != "procedural"]
  for n in names[a.shard::a.nshards]:
    m = process(n)
    print(f"{n:20s} ext={np.round(m['extents'], 2)} parts={len(m['visual'])} hulls={len(m['hulls'])} "
          f"faces={m['faces']} dims_mm={m['info'].get('dimensions')}", flush=True)


if __name__ == "__main__":
  main()
