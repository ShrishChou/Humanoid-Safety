"""Support objects (wall, desk, box, caster chair): geometry, friction, mass and MjSpec builders.

Pure MuJoCo (no torch / mjlab), shared by the mjlab training envs (hsafe.train.support,
hsafe.train.compliance) and the CPU harness (hsafe.s0).
"""

from __future__ import annotations

import math

import mujoco

OBJ = ("wall", "desk", "box", "chair")
HALF = {"wall": (0.06, 1.2, 0.9), "desk": (0.3, 0.5, 0.375), "box": (0.22, 0.22, 0.22), "chair": (0.33, 0.33, 0.5)}
TOP = {"wall": 1.8, "desk": 0.75, "box": 0.44, "chair": 0.5}
ROLLS = {"wall": 0.0, "desk": 0.0, "box": 0.0, "chair": 1.0}
BASE_MASS = {"desk": 22.0, "box": 8.0, "chair": 12.0}
MU = {"desk": 0.45, "box": 0.5, "chair": 0.02}
G = 9.81
PARK = 40.0
LIMBS = (r"left_(shoulder|elbow|wrist).*", r"right_(shoulder|elbow|wrist).*", r"left_(hip|knee|ankle).*",
         r"right_(hip|knee|ankle).*", r"waist.*")


# ------------------------------------------------------------------------------------------- objects

def _body(spec, name, free=True):
  b = spec.worldbody.add_body(name=name)
  if free:
    b.add_freejoint()
  return b


def wall_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "wall", free=False)
  hx, hy, hz = HALF["wall"]
  b.add_geom(name="wall_collision", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], pos=[0, 0, hz],
             rgba=[0.75, 0.75, 0.72, 1], friction=[0.8, 0.005, 0.0001])
  return s


def desk_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "desk")
  dx, dy = HALF["desk"][:2]
  b.add_geom(name="desk_top", type=mujoco.mjtGeom.mjGEOM_BOX, size=[dx, dy, 0.02], pos=[0, 0, 0.73], mass=18,
             rgba=[0.55, 0.4, 0.25, 1], friction=[0.8, 0.005, 0.0001])
  for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
    b.add_geom(name=f"desk_leg{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.02, 0.02, 0.355],
               pos=[sx * (dx - 0.03), sy * (dy - 0.03), 0.355], mass=1.0, rgba=[0.3, 0.3, 0.3, 1],
               friction=[MU["desk"], 0.005, 0.0001], priority=1)
  return s


def box_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "box")
  h = HALF["box"]
  b.add_geom(name="box_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=list(h), pos=[0, 0, h[2]], mass=BASE_MASS["box"],
             rgba=[0.75, 0.6, 0.35, 1], friction=[MU["box"], 0.005, 0.0001], priority=1)
  return s


def chair_spec() -> mujoco.MjSpec:
  s = mujoco.MjSpec()
  b = _body(s, "chair")
  for k in range(5):
    a = 2 * math.pi * k / 5
    b.add_geom(name=f"chair_caster{k}", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.025, 0, 0],
               pos=[0.3 * math.cos(a), 0.3 * math.sin(a), 0.025], mass=0.2, priority=2,
               friction=[MU["chair"], 0.001, 0.0001], rgba=[0.1, 0.1, 0.1, 1])
  b.add_geom(name="chair_base", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.05, 0.2, 0], pos=[0, 0, 0.25], mass=3,
             rgba=[0.3, 0.3, 0.3, 1], contype=0, conaffinity=0)
  b.add_geom(name="chair_seat", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.24, 0.24, 0.04], pos=[0, 0, 0.47], mass=5,
             rgba=[0.15, 0.15, 0.18, 1])
  b.add_geom(name="chair_back", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.03, 0.23, 0.25], pos=[-0.23, 0, 0.8],
             mass=3, rgba=[0.15, 0.15, 0.18, 1])
  return s


SPECS = {"wall": wall_spec, "desk": desk_spec, "box": box_spec, "chair": chair_spec}


def support_capacity(name: str, mass: float) -> float:
  """N a support can take before sliding or tipping: min(mu m g, m g d / h); the fixed wall 1000 N."""
  if name == "wall":
    return 1000.0
  return min(1000.0, MU[name] * mass * G, mass * G * min(HALF[name][0], HALF[name][1]) / min(TOP[name], 0.9))
