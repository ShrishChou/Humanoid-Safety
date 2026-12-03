"""Exact-configuration manifest saved next to every result: versions, hashes, sim options."""

from __future__ import annotations

import hashlib
import json
import platform
import subprocess
from pathlib import Path

import mujoco
import onnxruntime

from hsafe.model import ASSET_DIR, ROOT, sim_options


def sha256(p: Path) -> str:
  return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:16]


def git_rev() -> str:
  try:
    rev = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
                                  stderr=subprocess.DEVNULL, text=True).strip()
    dirty = subprocess.check_output(["git", "-C", str(ROOT), "status", "--porcelain", "src"],
                                    text=True).strip()
    return rev + ("+dirty" if dirty else "")
  except Exception:
    return "uncommitted"


def manifest(walker, extra: dict | None = None) -> dict:
  scene = ASSET_DIR / walker.scene
  return {
    "git": git_rev(), "python": platform.python_version(), "host": platform.node(),
    "mujoco": mujoco.__version__, "onnxruntime": onnxruntime.__version__,
    "scene": str(scene.relative_to(ROOT)), "scene_sha": sha256(scene / "scene.xml"),
    "sim_options": sim_options(scene),
    "policy": str(walker.path), "policy_sha": sha256(walker.path), "policy_run": walker.meta.run_path,
    **(extra or {}),
  }


def write(path: Path, walker, extra: dict | None = None) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(json.dumps(manifest(walker, extra), indent=2, default=str))
