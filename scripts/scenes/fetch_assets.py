"""Download scene meshes and textures listed in hsafe.scene_assets into scratch (raw, not in git).

Poly Haven (CC0): 1k glTF + binary buffer + base-colour textures only (normal/ARM maps are not used
by MuJoCo). Objaverse: the .glb via the objaverse package. Floor/wall textures: 1k diffuse JPG.

    uv run python scripts/scenes/fetch_assets.py [--raw ~/orcd/scratch/hsafe_assets_raw]
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import time
import urllib.request
from pathlib import Path

from hsafe.scene_assets import CATALOG, TEXTURES

UA = {"User-Agent": "hsafe-asset-fetch/0.1"}


def get(url: str) -> bytes:
  for i in range(4):
    try:
      with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=60) as r:
        return r.read()
    except Exception:
      if i == 3:
        raise
      time.sleep(2 * (i + 1))


def fetch_polyhaven_model(pid: str, out: Path) -> None:
  if (out / "done").exists():
    return
  out.mkdir(parents=True, exist_ok=True)
  files = json.loads(get(f"https://api.polyhaven.com/files/{pid}"))
  g = files["gltf"]["1k"]["gltf"]
  gltf = json.loads(get(g["url"]))
  keep = {img["uri"] for img in gltf.get("images", [])}
  base_tex = set()
  for m in gltf.get("materials", []):
    t = m.get("pbrMetallicRoughness", {}).get("baseColorTexture")
    if t is not None:
      base_tex.add(gltf["images"][gltf["textures"][t["index"]]["source"]]["uri"])
  for rel, info in g["include"].items():
    if rel in keep and rel not in base_tex:
      continue                           # skip normal / ARM maps
    p = out / rel
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(get(info["url"]))
  (out / f"{pid}.gltf").write_text(json.dumps(gltf))
  info = json.loads(get(f"https://api.polyhaven.com/info/{pid}"))
  (out / "info.json").write_text(json.dumps({k: info.get(k) for k in ("name", "authors", "dimensions")}))
  (out / "done").write_text("")


def fetch_polyhaven_texture(tid: str, out: Path) -> None:
  p = out / f"{tid}.jpg"
  if p.exists():
    return
  out.mkdir(parents=True, exist_ok=True)
  files = json.loads(get(f"https://api.polyhaven.com/files/{tid}"))
  p.write_bytes(get(files["Diffuse"]["1k"]["jpg"]["url"]))


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--raw", default=os.path.expanduser("~/orcd/scratch/hsafe_assets_raw"))
  a = ap.parse_args()
  raw = Path(a.raw)
  obj_uids = []
  for spec in CATALOG.values():
    kind, _, ident = spec.source.partition(":")
    if kind == "polyhaven":
      fetch_polyhaven_model(ident, raw / "polyhaven" / ident)
      print("ok", spec.name, ident, flush=True)
    elif kind == "objaverse":
      obj_uids.append(ident)
  for name, tid in TEXTURES.items():
    fetch_polyhaven_texture(tid, raw / "textures")
    print("ok texture", name, tid, flush=True)
  if obj_uids:
    import objaverse
    objaverse._VERSIONED_PATH = str(raw / "objaverse" / "hf-objaverse-v1")
    paths = objaverse.load_objects(obj_uids, download_processes=1)
    ann = objaverse.load_annotations(obj_uids)
    for u, p in paths.items():
      d = raw / "objaverse" / u
      d.mkdir(parents=True, exist_ok=True)
      shutil.copy2(p, d / f"{u}.glb")
      a_ = ann[u]
      (d / "info.json").write_text(json.dumps({"name": a_.get("name"), "license": a_.get("license"),
                                               "author": a_.get("user", {}).get("username"),
                                               "url": a_.get("viewerUrl")}))
      print("ok objaverse", u, flush=True)


if __name__ == "__main__":
  main()
