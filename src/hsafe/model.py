"""Load the exported G1 scene as an MjSpec, let callers add scene objects, compile with mjlab's options.

No torch / mjlab import here, so CPU rollout workers stay light.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Callable

import mujoco

ROOT = Path(__file__).resolve().parents[2]
ASSET_DIR = ROOT / "assets"
DEFAULT_SCENE = ASSET_DIR / "g1_flat"

_INT = {"euler": mujoco.mjtIntegrator.mjINT_EULER,
        "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
        "implicit": mujoco.mjtIntegrator.mjINT_IMPLICIT,
        "rk4": mujoco.mjtIntegrator.mjINT_RK4}
_CONE = {"pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL, "elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC}
_SOLVER = {"newton": mujoco.mjtSolver.mjSOL_NEWTON, "cg": mujoco.mjtSolver.mjSOL_CG,
           "pgs": mujoco.mjtSolver.mjSOL_PGS}
_JAC = {"auto": mujoco.mjtJacobian.mjJAC_AUTO, "dense": mujoco.mjtJacobian.mjJAC_DENSE,
        "sparse": mujoco.mjtJacobian.mjJAC_SPARSE}


def sim_options(scene_dir: Path = DEFAULT_SCENE) -> dict:
  return json.loads((scene_dir / "sim_options.json").read_text())


def load_spec(scene_dir: Path = DEFAULT_SCENE) -> mujoco.MjSpec:
  xml = next(p for p in scene_dir.glob("*.xml"))
  return mujoco.MjSpec.from_file(str(xml))


def apply_options(m: mujoco.MjModel, o: dict) -> None:
  m.opt.timestep = o["timestep"]
  m.opt.integrator = _INT[o["integrator"]]
  m.opt.cone = _CONE[o["cone"]]
  m.opt.solver = _SOLVER[o["solver"]]
  m.opt.jacobian = _JAC[o["jacobian"]]
  m.opt.impratio = o["impratio"]
  m.opt.gravity[:] = o["gravity"]
  m.opt.iterations = o["iterations"]
  m.opt.tolerance = o["tolerance"]
  m.opt.ls_iterations = o["ls_iterations"]
  m.opt.ls_tolerance = o["ls_tolerance"]
  m.opt.ccd_iterations = o["ccd_iterations"]
  assert not o["disableflags"] and not o["enableflags"], "flag mapping not implemented"


def build_model(edit: Callable[[mujoco.MjSpec], None] | None = None,
                scene_dir: Path = DEFAULT_SCENE) -> mujoco.MjModel:
  """Compile the robot scene, optionally after `edit(spec)` adds walls / furniture / people."""
  spec = load_spec(scene_dir)
  if edit is not None:
    edit(spec)
  m = spec.compile()
  apply_options(m, sim_options(scene_dir))
  return m
