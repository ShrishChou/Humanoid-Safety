"""Export the exact G1 scene mjlab trains `Mjlab-Velocity-Flat-Unitree-G1` on, for the CPU harness.

Writes assets/g1_flat/ (MJCF + meshes) and assets/g1_flat/sim_options.json, then reloads the
export through hsafe.model.load_spec and checks it against the mjlab-compiled model field by field.

    uv run python scripts/export_model.py
"""

from __future__ import annotations

import dataclasses
import json
from pathlib import Path

import mujoco
import numpy as np
from mjlab.scene import Scene
from mjlab.tasks.velocity.config.g1.env_cfgs import unitree_g1_flat_env_cfg
from mjlab.utils.spec import export_spec

from hsafe.model import ASSET_DIR, build_model

OUT = ASSET_DIR / "g1_flat"


def main() -> None:
  cfg = unitree_g1_flat_env_cfg(play=True)
  cfg.scene.num_envs = 1
  scene = Scene(cfg.scene, device="cpu")
  ref = scene.compile()
  cfg.sim.mujoco.apply(ref)

  OUT.mkdir(parents=True, exist_ok=True)
  export_spec(scene.spec, OUT)
  # export_spec copies only in-memory assets, and the attached robot spec keeps its meshes on disk:
  # copy every referenced mesh the export left out from mjlab's G1 asset folder.
  import shutil
  import xml.etree.ElementTree as ET

  import mjlab.asset_zoo.robots.unitree_g1 as g1pkg
  src = Path(g1pkg.__file__).parent / "xmls" / "assets"
  for el in ET.parse(OUT / "scene.xml").getroot().iter():
    f = el.get("file")
    if f and not (OUT / "assets" / f).exists():
      (OUT / "assets" / f).parent.mkdir(parents=True, exist_ok=True)
      shutil.copy2(src / Path(f).name, OUT / "assets" / f)
  opts = dataclasses.asdict(cfg.sim.mujoco)
  opts["decimation"] = cfg.decimation
  (OUT / "sim_options.json").write_text(json.dumps(opts, indent=2))

  m = build_model()  # reload through the harness path
  checks = {
    "nq": (ref.nq, m.nq), "nv": (ref.nv, m.nv), "nu": (ref.nu, m.nu), "ngeom": (ref.ngeom, m.ngeom),
    "timestep": (ref.opt.timestep, m.opt.timestep), "integrator": (ref.opt.integrator, m.opt.integrator),
    "cone": (ref.opt.cone, m.opt.cone), "iterations": (ref.opt.iterations, m.opt.iterations),
  }
  for k, (a, b) in checks.items():
    assert a == b, f"{k}: mjlab {a} != export {b}"
  for f in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "dof_armature",
            "dof_damping", "dof_frictionloss", "geom_friction", "geom_condim", "geom_contype",
            "geom_conaffinity", "body_mass", "jnt_range"):
    a, b = getattr(ref, f), getattr(m, f)
    assert np.allclose(a, b), f"{f} differs (max |d|={np.abs(a - b).max():.3g})"
  names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m.nu)]
  print(f"exported {OUT}  nq={m.nq} nv={m.nv} nu={m.nu} ngeom={m.ngeom} dt={m.opt.timestep}"
        f" decimation={opts['decimation']}")
  print("actuators:", ", ".join(n.split("/")[-1] for n in names))
  print("keys:", [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_KEY, i) for i in range(m.nkey)])


if __name__ == "__main__":
  main()
