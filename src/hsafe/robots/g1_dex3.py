"""G1 with Unitree Dex3 hands for mjlab (Phase 0).

Starts from G1-Force-Movement's G1 (same joints, actuators, collision classes and grasp sites) and
replaces each rubber hand with the Dex3 from MuJoCo Menagerie (unitree_g1/g1_with_hands.xml, BSD-3,
(c) Unitree): palm mesh and inertia on the wrist-yaw link, plus thumb/index/middle finger bodies with
Menagerie masses, inertias and collision geometry.

Fingers are *fixed* (welded) in a posture for now -- default "open palm" -- so the robot keeps its
29 actuated joints and the walker's observation/action layout (checkpoints load unchanged). Palm
bracing is the first target; actuated finger synergies (edge grip) come later.

Select it in hsafe tasks / export with HSAFE_ROBOT=g1_dex3.
"""

from __future__ import annotations

import copy
import os
from pathlib import Path

import mujoco
import numpy as np

MENAGERIE = Path(os.environ.get("MENAGERIE_G1", Path.home() / "ext/mujoco_menagerie/unitree_g1"))

# finger joint angles of the fixed postures (rad), Menagerie joint conventions
POSTURES = {
  "open": {"thumb_0": 0.0, "thumb_1": 0.0, "thumb_2": 0.0, "middle_0": 0.0, "middle_1": 0.0,
           "index_0": 0.0, "index_1": 0.0},
  "brace": {"thumb_0": 0.0, "thumb_1": 0.3, "thumb_2": 0.3, "middle_0": -0.2, "middle_1": -0.2,
            "index_0": -0.2, "index_1": -0.2},
}

# Menagerie Dex3 subtree, transcribed (left hand; right is mirrored in y where Menagerie mirrors)
_WRIST_INERTIA = {"pos": [0.0885506, 0.00212216, -0.000374562], "quat": [0.487149, 0.493844, 0.513241, 0.505358],
                  "mass": 0.457415, "diag": [0.00105989, 0.000895419, 0.000323842]}


def _load_menagerie_hand(side: str) -> mujoco.MjSpec:
  return mujoco.MjSpec.from_file(str(MENAGERIE / "g1_with_hands.xml"))


def attach_dex3(spec: mujoco.MjSpec, posture: str = "open") -> mujoco.MjSpec:
  """Replace both rubber hands in a G1 spec (G1-Force-Movement layout) with fixed Dex3 hands."""
  src = mujoco.MjSpec.from_file(str(MENAGERIE / "g1_with_hands.xml"))
  angles = POSTURES[posture]
  for side in ("left", "right"):
    wrist = spec.body(f"{side}_wrist_yaw_link")
    swrist = src.body(f"{side}_wrist_yaw_link")
    # wrist-yaw link inertia from Menagerie (includes the Dex3 palm)
    wrist.ipos, wrist.iquat = list(swrist.ipos), list(swrist.iquat)
    wrist.mass, wrist.inertia = swrist.mass, list(swrist.inertia)
    wrist.explicitinertial = True
    # drop the rubber hand visual + capsule collision
    for g in list(wrist.geoms):
      if (g.meshname or "").endswith("rubber_hand") or g.name == f"{side}_hand_collision":
        spec.delete(g)
    # palm visual + collision (mesh) from Menagerie
    for g in swrist.geoms:
      if (g.meshname or "") == f"{side}_hand_palm_link":
        ng = wrist.add_geom()
        ng.type, ng.meshname, ng.pos, ng.quat = mujoco.mjtGeom.mjGEOM_MESH, g.meshname, list(g.pos), list(g.quat)
        if g.contype or g.conaffinity:
          ng.name = f"{side}_hand_collision"
        else:
          ng.contype = ng.conaffinity = 0
          ng.group = 2
          ng.density = 0
    # finger bodies, welded at the posture angles (joint rotations folded into body quats)
    for fb in [b for b in swrist.bodies if "hand_" in b.name]:
      _copy_finger(spec, src, wrist, fb, side, angles)
  # meshes used by the new geoms
  have = {m.name or Path(m.file).stem for m in spec.meshes}
  for m in src.meshes:
    name = m.name or Path(m.file).stem
    if "hand" in name and name not in have and "rubber" not in name:
      spec.add_mesh(name=name, file=str(MENAGERIE / "assets" / Path(m.file).name))
  return spec


def _axis_angle_quat(axis, angle):
  axis = np.asarray(axis, float)
  axis = axis / np.linalg.norm(axis)
  return np.r_[np.cos(angle / 2), np.sin(angle / 2) * axis]


def _qmul(a, b):
  w1, x1, y1, z1 = a
  w2, x2, y2, z2 = b
  return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                   w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def _copy_finger(spec, src, parent, sb, side, angles):
  nb = parent.add_body(name=sb.name, pos=list(sb.pos))
  q = np.asarray(sb.quat, float)
  for j in sb.joints:                                   # weld: rotate the body by the posture angle
    key = j.name.replace(f"{side}_hand_", "").replace("_joint", "")
    q = _qmul(q, _axis_angle_quat(j.axis, angles.get(key, 0.0)))
  nb.quat = list(q)
  nb.ipos, nb.iquat, nb.mass, nb.inertia = list(sb.ipos), list(sb.iquat), sb.mass, list(sb.inertia)
  nb.explicitinertial = True
  for k, g in enumerate(sb.geoms):
    ng = nb.add_geom()
    ng.type, ng.pos, ng.quat, ng.size = g.type, list(g.pos), list(g.quat), list(g.size)
    if g.type == mujoco.mjtGeom.mjGEOM_MESH:
      ng.meshname = g.meshname
    if g.contype == 0 and g.conaffinity == 0:          # visual
      ng.contype = ng.conaffinity = 0
      ng.group = 2
      ng.density = 0
    else:
      ng.name = f"{sb.name.replace('_link', '')}_{k}_collision"
  for c in sb.bodies:
    _copy_finger(spec, src, nb, c, side, angles)


def get_g1_dex3_robot_cfg(posture: str = "open"):
  """mjlab EntityCfg: G1-Force-Movement's G1 robot config with Dex3 hands."""
  from humanoid_carry_mjlab.constants import get_g1_robot_cfg, get_spec
  cfg = get_g1_robot_cfg()
  cfg = copy.deepcopy(cfg)
  cfg.spec_fn = lambda: attach_dex3(get_spec(), posture)
  return cfg


def maybe_use_dex3(cfg) -> None:
  """Swap the robot entity in an env cfg when HSAFE_ROBOT=g1_dex3."""
  if os.environ.get("HSAFE_ROBOT", "") == "g1_dex3":
    cfg.scene.entities["robot"] = get_g1_dex3_robot_cfg(os.environ.get("HSAFE_DEX3_POSTURE", "open"))
