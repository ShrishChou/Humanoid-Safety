"""Export a G1-Force-Movement Stage-1 checkpoint to ONNX for the CPU harness, with mjlab-style metadata.

The repo's BimanualReach runner never exports ONNX, so this rebuilds the actor (rsl_rl
EmpiricalNormalization + MLP/ELU) from the checkpoint on CPU and reads the deployment contract
(joint order, default pose, action scale, PD gains, observation order) from the training env config
itself. It also compiles the training scene on CPU and compares it with the harness model; if they
differ, it exports the training scene to assets/g1fm_flat/ so evaluations use the exact physics.

Run with the G1-Force-Movement venv:
    ~/G1-Force-Movement/.venv/bin/python scripts/export_g1fm_onnx.py <run_dir> [model_3999.pt]
For a calm walker trained with the in-loop low-pass add --filter-alpha=0.6 (stored in the metadata and
applied by G1Sim automatically). For walker A (person-aware) add --person-aware: observation order then comes from
hsafe.train.person_aware (person_rel appended); physics is still compared on the base scene, since the
training person is replaced in the harness by its own person proxies.
"""

from __future__ import annotations

import dataclasses
import json
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import onnx
import torch
from torch import nn

HS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HS / "src"))
G1FM = Path.home() / "G1-Force-Movement"
sys.path.insert(0, str(G1FM / "src"))

import humanoid_carry_mjlab.registry  # noqa: E402,F401  (import order avoids a circular import)
from humanoid_carry_mjlab.env_cfg_stage1 import unitree_g1_bimanual_reach_flat_env_cfg  # noqa: E402
from mjlab.scene import Scene  # noqa: E402
from mjlab.utils.spec import export_spec  # noqa: E402

from hsafe.model import ASSET_DIR, build_model  # noqa: E402


class Actor(nn.Module):
  def __init__(self, sd: dict):
    super().__init__()
    self.register_buffer("mean", sd["obs_normalizer._mean"].float())
    self.register_buffer("std", sd["obs_normalizer._std"].float())
    dims = [sd[f"mlp.{i}.weight"].shape for i in (0, 2, 4, 6)]
    layers = []
    for j, (o, i) in enumerate(dims):
      lin = nn.Linear(i, o)
      lin.weight.data = sd[f"mlp.{2 * j}.weight"].float()
      lin.bias.data = sd[f"mlp.{2 * j}.bias"].float()
      layers += [lin] + ([nn.ELU()] if j < 3 else [])
    self.mlp = nn.Sequential(*layers)
    self.eps = 1e-2      # rsl_rl EmpiricalNormalization default

  def forward(self, obs):
    return self.mlp((obs - self.mean) / (self.std + self.eps))


def resolve(patterns: dict, name: str, default=None) -> float:
  hits = [v for k, v in patterns.items() if re.fullmatch(k, name)]
  if not hits:
    if default is None:
      raise KeyError(name)
    return default
  assert len(set(hits)) == 1, f"{name}: ambiguous {hits}"
  return float(hits[0])


def compare(ref: mujoco.MjModel, m: mujoco.MjModel) -> list[str]:
  diffs = []
  for k in ("nq", "nv", "nu", "nbody", "ngeom"):
    if getattr(ref, k) != getattr(m, k):
      diffs.append(f"{k}: training {getattr(ref, k)} vs harness {getattr(m, k)}")
  if diffs:
    return diffs
  for f in ("actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "dof_armature", "dof_damping",
            "dof_frictionloss", "body_mass", "body_inertia", "body_ipos", "jnt_range", "geom_friction",
            "geom_condim", "geom_size", "geom_pos", "geom_contype", "geom_conaffinity"):
    a, b = getattr(ref, f), getattr(m, f)
    if a.shape != b.shape or not np.allclose(a, b, atol=1e-6):
      diffs.append(f"{f}: max|d|={np.abs(a - b).max() if a.shape == b.shape else 'shape'}")
  for k in ("timestep", "iterations", "integrator", "cone", "impratio"):
    if getattr(ref.opt, k) != getattr(m.opt, k):
      diffs.append(f"opt.{k}: {getattr(ref.opt, k)} vs {getattr(m.opt, k)}")
  return diffs


def main() -> None:
  person_aware = "--person-aware" in sys.argv
  argv = [a for a in sys.argv if a != "--person-aware"]
  filt = next((a.split("=", 1)[1] for a in argv if a.startswith("--filter-alpha=")), None)
  argv = [a for a in argv if not a.startswith("--filter-alpha=")]
  run = Path(argv[1])
  ckpt = argv[2] if len(argv) > 2 else max(run.glob("model_*.pt"),
                                                   key=lambda p: int(p.stem.split("_")[1])).name
  cfg = unitree_g1_bimanual_reach_flat_env_cfg(play=True)
  from hsafe.robots.g1_dex3 import MENAGERIE, maybe_use_dex3
  maybe_use_dex3(cfg)                          # HSAFE_ROBOT=g1_dex3 -> Dex3 hands
  cfg.scene.num_envs = 1
  scene = Scene(cfg.scene, device="cpu")
  ref = scene.compile()
  cfg.sim.mujoco.apply(ref)

  diffs = compare(ref, build_model())
  scene_name = "g1_flat"
  if diffs:
    scene_name = "g1dex3_flat" if __import__("os").environ.get("HSAFE_ROBOT") == "g1_dex3" else "g1fm_flat"
    out = ASSET_DIR / scene_name
    out.mkdir(parents=True, exist_ok=True)
    export_spec(scene.spec, out)
    for el in ET.parse(out / "scene.xml").getroot().iter():
      f = el.get("file")
      if f and not (out / "assets" / f).exists():
        cands = list((G1FM / "assets").rglob(Path(f).name)) or list((MENAGERIE / "assets").glob(Path(f).name))
        assert cands, f"mesh {f} not found"
        (out / "assets" / f).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(cands[0], out / "assets" / f)
    opts = dataclasses.asdict(cfg.sim.mujoco)
    opts["decimation"] = cfg.decimation
    (out / "sim_options.json").write_text(json.dumps(opts, indent=2))
    again = compare(ref, build_model(scene_dir=out))
    assert not again, f"re-exported training scene still differs: {again}"
    print("training scene differs from harness g1_flat:", "; ".join(diffs))
    print(f"-> exported training scene to {out} (verified identical)")
  else:
    print("training scene identical to harness g1_flat")

  # deployment contract
  robot_cfg = cfg.scene.entities["robot"]
  jn = [mujoco.mj_id2name(ref, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(ref.njnt)
        if ref.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE]
  jn = [n.split("/", 1)[1] for n in jn]
  default = [resolve(robot_cfg.init_state.joint_pos, n, 0.0) for n in jn]
  scale_cfg = cfg.actions["joint_pos"].scale
  scale = [resolve(scale_cfg, n) if isinstance(scale_cfg, dict) else float(scale_cfg) for n in jn]
  act_of = {ref.actuator_trnid[a, 0]: a for a in range(ref.nu)}
  jid = [mujoco.mj_name2id(ref, mujoco.mjtObj.mjOBJ_JOINT, "robot/" + n) for n in jn]
  kp = [float(ref.actuator_gainprm[act_of[j], 0]) for j in jid]
  kd = [float(-ref.actuator_biasprm[act_of[j], 2]) for j in jid]
  obs_cfg = cfg
  if person_aware:
    from hsafe.train.person_aware import person_aware_env_cfg
    obs_cfg = person_aware_env_cfg(play=True)
  obs_names = list(obs_cfg.observations["actor"].terms)
  offset = cfg.actions["joint_pos"].use_default_offset if hasattr(cfg.actions["joint_pos"],
                                                                   "use_default_offset") else True
  assert offset, "harness assumes target = default + scale * action"

  sd = torch.load(run / ckpt, map_location="cpu", weights_only=False)["actor_state_dict"]
  actor = Actor(sd).eval()
  path = run / f"{Path(ckpt).stem}.onnx"
  torch.onnx.export(actor, torch.zeros(1, actor.mean.shape[1]), str(path), input_names=["obs"],
                    output_names=["actions"], opset_version=18, dynamo=False)
  mo = onnx.load(str(path))
  meta = {
    "run_path": f"{run.name}/{ckpt}", "joint_names": ",".join(jn),
    "default_joint_pos": ",".join(f"{x:.4f}" for x in default),
    "action_scale": ",".join(f"{x:.4f}" for x in scale),
    "joint_stiffness": ",".join(f"{x:.4f}" for x in kp), "joint_damping": ",".join(f"{x:.4f}" for x in kd),
    "observation_names": ",".join(obs_names), "command_names": ",".join(cfg.commands),
    "scene": scene_name,
  }
  if filt is not None:                       # walker trained with hsafe.train.calm's in-loop low-pass
    meta["action_filter"] = f"ema:{float(filt)}:raw"
  for k, v in meta.items():
    e = mo.metadata_props.add()
    e.key, e.value = k, v
  onnx.save(mo, str(path))
  print(f"wrote {path}\n  obs {obs_names} ({actor.mean.shape[1]} dims)")


if __name__ == "__main__":
  main()
