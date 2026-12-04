"""Furnished scenes around the walker's route: house, factory, school, sidewalk (3 layouts each).

Convention: the robot starts at the origin facing +x and its nominal route runs along y = 0 from
x = 0 to x = 6. Every layout places furniture, movable objects and standing-person proxies at
realistic distances from that route. A seed jitters placements and swaps equivalent assets, so one
layout yields many variants.

    scene = make_scene("house_living", seed=3)
    sim = G1Sim(walker, scene_edit=scene.add_to)

Objects come from hsafe.scene_assets (meshes in assets/scene_objects/, built by
scripts/scenes/process_assets.py). Physics conventions are documented there and in docs/SCENES.md.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from hsafe.model import ASSET_DIR
from hsafe.scene_assets import CATALOG, TEXTURES

OBJ_DIR = ASSET_DIR / "scene_objects"
TEX_DIR = Path.home() / "orcd/scratch/hsafe_assets_raw/textures"
TEX_CACHE = ASSET_DIR / "scene_textures"
PERSON_R, PERSON_H = 0.20, 1.70
CASTER_MU = 0.02            # nylon/PU caster rolling-resistance coefficient on hard floor
LIFT = 0.01                 # hulls of rolling objects ride 1 cm above the floor on their wheels
WALL_H = 2.6
CORRIDOR_HALF = 0.42        # m: objects are kept out of |y| < this along the route (robot + arms + margin)


@dataclass
class Obj:
  asset: str
  x: float
  y: float
  facing: float = 0.0       # direction the object's front faces, deg (0 = +x, 90 = +y)
  z: float = 0.0


@dataclass
class Box:
  """Static architecture: walls, counters, curbs, lockers."""
  center: tuple
  half: tuple
  material: str             # texture key from TEXTURES, or "rgba:r,g,b"
  collide: bool = True
  name: str = ""


@dataclass
class Scene:
  name: str
  kind: str
  seed: int
  floor: str
  objects: list[Obj] = field(default_factory=list)
  boxes: list[Box] = field(default_factory=list)
  people: list[tuple] = field(default_factory=list)
  floor_z: float = 0.0       # terrain plane height (sidewalk scenes lower the road)
  outdoor: bool = False
  extent: tuple = (-1.5, 7.5, -3.0, 3.0)
  cam_elevation: float = -38.0   # overview camera; steeper for narrow hallways

  # -- MjSpec construction --------------------------------------------------------------------------
  def add_to(self, spec: mujoco.MjSpec) -> None:
    _Builder(spec, self).build()


def _png(key: str) -> Path:
  """Floor/wall texture as PNG (MuJoCo reads PNG), cached in assets/scene_textures/."""
  TEX_CACHE.mkdir(parents=True, exist_ok=True)
  p = TEX_CACHE / f"{key}.png"
  if not p.exists():
    from PIL import Image
    img = Image.open(TEX_DIR / f"{TEXTURES[key]}.jpg").convert("RGB")
    img.thumbnail((1024, 1024))
    img.save(p)
  return p


class _Builder:
  def __init__(self, spec: mujoco.MjSpec, scene: Scene):
    self.s, self.sc = spec, scene
    self.loaded: set[str] = set()
    self.mats: set[str] = set()
    self.n = 0

  def build(self) -> None:
    s, sc = self.s, self.sc
    s.visual.global_.offwidth, s.visual.global_.offheight = 1920, 1080
    s.visual.quality.shadowsize = 8192
    # floor: keep the training terrain geom (same physics), swap its texture
    for t in s.textures:
      if t.name == "groundplane":
        t.builtin = mujoco.mjtBuiltin.mjBUILTIN_NONE
        t.file = str(_png(sc.floor))
    for m in s.materials:
      if m.name == "groundplane":
        m.texuniform, m.texrepeat = True, [0.5, 0.5]
    terrain = s.geom("terrain")
    terrain.pos = [0, 0, sc.floor_z]
    sky = s.add_texture(name="hs_sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                        rgb1=[0.55, 0.7, 0.9] if sc.outdoor else [0.85, 0.85, 0.85],
                        rgb2=[0.95, 0.95, 0.95], width=512, height=512)
    del sky
    x0, x1, y0, y1 = sc.extent
    for i, (dx, dy) in enumerate([(0.25, 0.25), (0.75, 0.75), (0.25, 0.75), (0.75, 0.25)]):
      li = s.worldbody.add_light(name=f"hs_light{i}", pos=[x0 + dx * (x1 - x0), y0 + dy * (y1 - y0), 3.2],
                                 dir=[0, 0, -1], castshadow=(i == 0))
      li.diffuse = [0.35, 0.35, 0.35]
    for b in sc.boxes:
      self.box(b)
    for o in sc.objects:
      self.obj(o)
    for k, (px, py) in enumerate(sc.people):
      self.person(k, px, py)

  # materials --------------------------------------------------------------------------------------
  def material(self, key: str, uniform_repeat: float = 1.0) -> str:
    name = "hs_mat_" + key.replace(":", "_").replace(",", "_").replace(".", "p")
    if name in self.mats:
      return name
    self.mats.add(name)
    mat = self.s.add_material(name=name)
    if key.startswith("rgba:"):
      mat.rgba = [float(v) for v in key[5:].split(",")] + ([1.0] if key.count(",") == 2 else [])
    else:
      self.s.add_texture(name=name + "_tex", type=mujoco.mjtTexture.mjTEXTURE_2D, file=str(_png(key)))
      tx = list(mat.textures)
      tx[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name + "_tex"
      mat.textures = tx
      mat.texuniform, mat.texrepeat = True, [uniform_repeat, uniform_repeat]
    return name

  def box(self, b: Box) -> None:
    g = self.s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=list(b.center), size=list(b.half),
                                  material=self.material(b.material))
    self.n += 1
    g.name = b.name or f"hs_box{self.n}"
    if not b.collide:
      g.contype = g.conaffinity = 0

  # objects ----------------------------------------------------------------------------------------
  def _load_asset(self, name: str) -> dict:
    meta = json.loads((OBJ_DIR / name / "meta.json").read_text())
    if name in self.loaded:
      return meta
    self.loaded.add(name)
    for i, v in enumerate(meta["visual"]):
      self.s.add_mesh(name=f"{name}_vis{i}", file=str(OBJ_DIR / name / v["mesh"]))
      mat = self.s.add_material(name=f"{name}_mat{i}", rgba=v["rgba"])
      if "texture" in v:
        self.s.add_texture(name=f"{name}_tex{i}", type=mujoco.mjtTexture.mjTEXTURE_2D,
                           file=str(OBJ_DIR / name / v["texture"]))
        tx = list(mat.textures)
        tx[mujoco.mjtTextureRole.mjTEXROLE_RGB] = f"{name}_tex{i}"
        mat.textures = tx
    for j, h in enumerate(meta["hulls"]):
      self.s.add_mesh(name=f"{name}_hull{j}", file=str(OBJ_DIR / name / h["mesh"]))
    return meta

  def obj(self, o: Obj) -> None:
    spec = CATALOG[o.asset]
    if spec.source == "procedural":
      return getattr(self, "proc_" + o.asset)(o)
    meta = self._load_asset(o.asset)
    self.n += 1
    yaw = np.deg2rad(o.facing + 90.0)           # imported fronts face -y
    rolling = spec.dynamics == "rolling"
    body = self.s.worldbody.add_body(name=f"obj{self.n}_{o.asset}", pos=[o.x, o.y, o.z + 0.002],
                                     quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    if spec.dynamics != "fixed":
      body.add_freejoint()
    lift = LIFT if rolling else 0.0
    for i, v in enumerate(meta["visual"]):
      body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"{o.asset}_vis{i}", material=f"{o.asset}_mat{i}",
                    contype=0, conaffinity=0, group=2, density=0, pos=[0, 0, lift])
    wheel_mass = 0.3 * len(spec.wheels)
    dens = max(spec.mass - wheel_mass, 0.1) / max(meta["hull_volume"], 1e-6)
    for j, h in enumerate(meta["hulls"]):
      g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"{o.asset}_hull{j}", group=3,
                        rgba=[0.6, 0.3, 0.3, 0.4], pos=[0, 0, lift], priority=1,
                        friction=[spec.mu, 0.005, 0.0001], density=dens if spec.dynamics != "fixed" else 0)
      g.name = f"obj{self.n}_hull{j}"
    hx, hy, _ = (np.asarray(meta["extents"]) / 2).tolist()
    for k, (u, v, r, kind) in enumerate(spec.wheels):
      p = [u * hx, v * hy, r]
      if kind == "caster":
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[r, 0, 0], pos=p, priority=2, mass=0.3,
                      friction=[CASTER_MU, 0.001, 0.0001], group=3, rgba=[0.2, 0.2, 0.2, 0.5],
                      name=f"obj{self.n}_wheel{k}")
      else:                                     # fixed-axis wheel on a hinge about body y
        wb = body.add_body(pos=p)
        wb.add_joint(type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], damping=0.02)
        wb.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r, 0.015, 0], quat=[0.7071068, 0.7071068, 0, 0],
                    priority=2, mass=0.3, friction=[0.8, 0.005, 0.0001], group=3, rgba=[0.2, 0.2, 0.2, 0.5],
                    name=f"obj{self.n}_wheel{k}")

  def proc_office_chair(self, o: Obj) -> None:
    """Task chair: 0.68 m five-star base, 50 mm casters, gas column, swivelling seat + back, 12 kg."""
    self.n += 1
    yaw = np.deg2rad(o.facing)
    body = self.s.worldbody.add_body(name=f"obj{self.n}_office_chair", pos=[o.x, o.y, o.z + 0.002],
                                     quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    body.add_freejoint()
    dark, grey = [0.12, 0.12, 0.13, 1], [0.35, 0.36, 0.38, 1]
    r_c = 0.025
    for k in range(5):
      a = 2 * np.pi * k / 5
      end = np.array([0.31 * np.cos(a), 0.31 * np.sin(a)])
      body.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[0, 0, 0.09, end[0], end[1], 0.07],
                    size=[0.018, 0, 0], rgba=dark, mass=0.5, priority=1, friction=[0.4, 0.005, 0.0001])
      body.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, pos=[end[0], end[1], r_c], size=[r_c, 0, 0],
                    rgba=[0.05, 0.05, 0.05, 1], mass=0.1, priority=2, friction=[CASTER_MU, 0.001, 0.0001],
                    name=f"obj{self.n}_wheel{k}")
    body.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[0, 0, 0.25], size=[0.025, 0.16, 0], rgba=grey,
                  mass=1.0, priority=1, friction=[0.4, 0.005, 0.0001])
    seat = body.add_body(pos=[0, 0, 0.42])
    seat.add_joint(type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1], damping=0.3)
    seat.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, 0, 0.04], size=[0.24, 0.24, 0.045], rgba=dark,
                  mass=3.5, priority=1, friction=[0.5, 0.005, 0.0001])
    seat.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.23, 0, 0.4], size=[0.03, 0.23, 0.26], rgba=dark,
                  mass=2.5, priority=1, friction=[0.5, 0.005, 0.0001])
    seat.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.19, 0, 0.16], size=[0.03, 0.05, 0.1], rgba=grey,
                  mass=0.5, priority=1)
    for sgn in (-1, 1):
      seat.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, sgn * 0.25, 0.2], size=[0.13, 0.025, 0.015],
                    rgba=dark, mass=0.4, priority=1)
      seat.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.05, sgn * 0.25, 0.12], size=[0.015, 0.015, 0.08],
                    rgba=grey, mass=0.2, priority=1)

  def person(self, k: int, x: float, y: float) -> None:
    b = self.s.worldbody.add_body(name=f"person_{k}", mocap=True, pos=[x, y, 0])
    g = b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[PERSON_R, (PERSON_H - 2 * PERSON_R) / 2, 0],
                   pos=[0, 0, PERSON_H / 2], rgba=[0.95, 0.55, 0.25, 1])
    g.name = f"person_{k}"
    b.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.11, 0, 0], pos=[0, 0, PERSON_H + 0.05],
               rgba=[0.95, 0.75, 0.6, 1], contype=0, conaffinity=0, group=2)


# ---------------------------------------------------------------------------------------------------
# layouts
# ---------------------------------------------------------------------------------------------------

def _room(x0, x1, y0, y1, wall: str, open_sides: tuple = ()) -> list[Box]:
  t = 0.06
  h = WALL_H / 2
  out = []
  if "x0" not in open_sides:
    out.append(Box((x0 - t, (y0 + y1) / 2, h), (t, (y1 - y0) / 2 + t, h), wall))
  if "x1" not in open_sides:
    out.append(Box((x1 + t, (y0 + y1) / 2, h), (t, (y1 - y0) / 2 + t, h), wall))
  if "y0" not in open_sides:
    out.append(Box(((x0 + x1) / 2, y0 - t, h), ((x1 - x0) / 2 + t, t, h), wall))
  if "y1" not in open_sides:
    out.append(Box(((x0 + x1) / 2, y1 + t, h), ((x1 - x0) / 2 + t, t, h), wall))
  return out


class _Rng:
  def __init__(self, seed: int):
    self.r = np.random.default_rng(seed)
    self.seed = seed

  def j(self, s: float = 0.12) -> float:          # position jitter (0 for seed 0: the canonical layout)
    return 0.0 if self.seed == 0 else float(self.r.uniform(-s, s))

  def a(self, s: float = 12.0) -> float:          # angle jitter
    return 0.0 if self.seed == 0 else float(self.r.uniform(-s, s))

  def pick(self, *opts):
    return opts[0] if self.seed == 0 else opts[int(self.r.integers(len(opts)))]

  def keep(self, p: float = 0.8) -> bool:
    return self.seed == 0 or bool(self.r.random() < p)


def house_living(r: _Rng) -> Scene:
  sc = Scene("house_living", "house", r.seed, floor=r.pick("wood_floor", "laminate"))
  sc.boxes = _room(-1.5, 7.5, -2.6, 2.6, r.pick("plaster_beige", "painted_plaster"))
  sofa = r.pick("sofa", "sofa_b")
  sc.objects = [
    Obj(sofa, 3.0 + r.j(), 2.05 + r.j(0.05), -90 + r.a(4)),
    Obj("coffee_table", 3.0 + r.j(), 1.05 + r.j(0.1), -90 + r.a()),
    Obj(r.pick("armchair", "armchair_modern"), 5.3 + r.j(), 1.7 + r.j(), -130 + r.a()),
    Obj("side_table", 1.5 + r.j(), 2.15, -90),
    Obj("console_table", 3.0 + r.j(), -2.3, 90),
    Obj("tv", 3.0 + r.j(0.05), -2.3, 90, z=0.965),
    Obj("bookshelf", 6.4 + r.j(), -2.4, 90),
    Obj("ottoman", 4.4 + r.j(0.2), -1.0 + r.j(0.2), r.a(90)),
  ]
  if r.keep():
    sc.objects.append(Obj("box_cardboard", 1.0 + r.j(0.3), -1.5 + r.j(0.3), r.a(90)))
  if r.keep(0.5):
    sc.objects.append(Obj("stroller", 6.5 + r.j(0.3), 1.0 + r.j(0.3), 180 + r.a(30)))
  sc.people = [(4.2 + r.j(0.3), 0.85 + r.j(0.2)), (6.8 + r.j(0.3), -0.7 + r.j(0.2))]
  return sc


def house_dining(r: _Rng) -> Scene:
  sc = Scene("house_dining", "house", r.seed, floor=r.pick("wood_floor", "floor_tiles"))
  sc.boxes = _room(-1.5, 7.5, -2.6, 3.4, r.pick("plaster_beige", "plaster_white"))
  sc.boxes.append(Box((3.5, -2.25, 0.45), (1.6, 0.32, 0.45), "rgba:0.85,0.83,0.78", name="counter"))
  tx, ty = 3.2 + r.j(), 1.85 + r.j(0.08)
  sc.objects = [Obj("dining_table", tx, ty, -90)]          # 2.26 x 1.39 m, long axis along the route
  for dx in (-0.55, 0.55):                                 # chairs on both long sides
    sc.objects.append(Obj("dining_chair", tx + dx + r.j(0.06), ty - 1.0 + r.j(0.06), 90 + r.a(10)))
    sc.objects.append(Obj("dining_chair", tx + dx + r.j(0.06), ty + 1.0 + r.j(0.06), -90 + r.a(10)))
  sc.objects[1].y -= 0.15 + (0.0 if r.seed == 0 else float(r.r.uniform(0, 0.2)))   # pulled out toward the route
  for k in range(3):
    sc.objects.append(Obj("bar_stool", 2.6 + 0.6 * k + r.j(0.05), -1.65 + r.j(0.05), r.a(180)))
  sc.objects += [Obj("cabinet", 6.4, 3.1, -90), Obj("nightstand", 0.4, 3.1, -90)]
  sc.people = [(tx + 1.55 + r.j(0.1), 1.0 + r.j(0.1)), (5.6 + r.j(0.3), -1.5 + r.j(0.2))]
  sc.extent = (-1.5, 7.5, -2.6, 3.4)
  return sc


def house_hallway(r: _Rng) -> Scene:
  sc = Scene("house_hallway", "house", r.seed, floor=r.pick("laminate", "wood_floor"))
  wall = r.pick("plaster_white", "painted_plaster")
  # 1.5 m hallway x < 3.5, opening into a home office
  sc.boxes = [Box((1.0, 0.96, WALL_H / 2), (2.5, 0.06, WALL_H / 2), wall),     # 1.8 m hallway
              Box((1.0, -0.96, WALL_H / 2), (2.5, 0.06, WALL_H / 2), wall),
              Box((-1.56, 0, WALL_H / 2), (0.06, 1.02, WALL_H / 2), wall)]
  sc.boxes += _room(3.5, 7.5, -2.4, 2.4, wall, open_sides=("x0",))
  sc.boxes += [Box((3.44, 1.68, WALL_H / 2), (0.06, 0.72, WALL_H / 2), wall),
               Box((3.44, -1.68, WALL_H / 2), (0.06, 0.72, WALL_H / 2), wall)]
  sc.objects = [
    Obj("side_table", 1.2 + r.j(0.3), 0.66, -90),
    Obj("teacher_desk", 6.4 + r.j(), 1.85, -90),
    Obj("office_chair", 6.3 + r.j(0.3), 1.0 + r.j(0.3), 90 + r.a(60)),
    Obj("bookshelf", 7.25, -1.2, 180),
    Obj("wheelchair", 4.6 + r.j(0.2), -1.7 + r.j(0.2), 90 + r.a(20)),
  ]
  if r.keep(0.7):
    sc.objects.append(Obj("box_cardboard", 2.2 + r.j(0.4), -0.67, r.a(8)))
  sc.people = [(5.2 + r.j(0.3), 0.35 + r.j(0.15)), (6.6 + r.j(0.3), -0.9 + r.j(0.2))]
  sc.extent = (-1.5, 7.5, -2.4, 2.4)
  sc.cam_elevation = -62.0
  return sc


def factory_aisle(r: _Rng) -> Scene:
  sc = Scene("factory_aisle", "factory", r.seed, floor=r.pick("concrete_painted", "concrete_worn"))
  sc.boxes = _room(-1.5, 7.5, -3.0, 3.0, r.pick("factory_wall", "corrugated"))
  shelves = []
  for x in np.arange(0.0, 7.0, 1.15):
    for side in (-1, 1):
      shelves.append(Obj(r.pick("shelves_steel", "shelves_steel_b"), float(x) + r.j(0.03),
                         side * (1.35 + r.j(0.03)), -90 * side))
  sc.objects = shelves + [
    Obj("tool_cart", 2.4 + r.j(0.3), -0.75 + r.j(0.05), -90 + r.a(10)),
    Obj("hand_truck", 4.1 + r.j(0.3), 0.8 + r.j(0.1), 180 + r.a(30)),
    Obj("drum_steel", 5.9 + r.j(0.2), 0.85 + r.j(0.05), r.a(180)),
    Obj("crate_plastic", 1.1 + r.j(0.3), 0.85, r.a(20)),
  ]
  if r.keep(0.6):
    sc.objects.append(Obj("drum_b", 6.8 + r.j(0.2), -0.8 + r.j(0.1), r.a(90)))
  sc.people = [(5.0 + r.j(0.4), -0.65 + r.j(0.1)), (7.1 + r.j(0.2), 0.5 + r.j(0.1))]
  return sc


def factory_workcell(r: _Rng) -> Scene:
  sc = Scene("factory_workcell", "factory", r.seed, floor=r.pick("concrete_worn", "concrete_painted"))
  sc.boxes = _room(-1.5, 7.5, -3.0, 3.0, r.pick("factory_wall", "corrugated"))
  sc.boxes += [Box((3.6, 2.3, 0.45), (1.0, 0.4, 0.45), "rgba:0.3,0.33,0.38", name="workbench"),
               Box((6.0, -2.0, 0.003), (1.5, 0.05, 0.003), "rgba:0.95,0.8,0.1", collide=False),
               Box((6.0, 0.9, 0.003), (1.5, 0.05, 0.003), "rgba:0.95,0.8,0.1", collide=False)]
  sc.objects = [
    Obj("drill_press", 1.5, 2.3, -90),
    Obj("tool_chest", 5.2 + r.j(0.2), 2.3, -90),
    Obj("welding_cart", 2.0 + r.j(0.3), -1.3 + r.j(0.2), 90 + r.a(40)),
    Obj("tool_cart", 3.9 + r.j(0.3), -0.95 + r.j(0.2), r.a(40)),
    Obj("generator", 5.8 + r.j(0.3), -2.2, r.a(30)),
    Obj("metal_stool", 3.4 + r.j(0.2), 1.6 + r.j(0.1), r.a(180)),
    Obj("wet_floor_sign", 6.0 + r.j(0.4), 0.55 + r.j(0.2), r.a(180)),
    Obj("plastic_container", 7.0, 2.3, 0),
    Obj("drum_b", 0.3 + r.j(0.2), -2.2, r.a(180)),
    Obj("propane_tank", 0.9 + r.j(0.2), -2.3, r.a(180)),
  ]
  sc.people = [(3.4 + r.j(0.2), 1.25 + r.j(0.1)), (4.8 + r.j(0.3), -0.7 + r.j(0.15))]
  return sc


def factory_loading(r: _Rng) -> Scene:
  sc = Scene("factory_loading", "factory", r.seed, floor=r.pick("concrete_painted", "concrete_worn"))
  sc.boxes = _room(-1.5, 7.5, -3.0, 3.0, r.pick("corrugated", "factory_wall"))
  objs = []
  for k in range(4):                               # crate stacks along the left side
    objs.append(Obj("crate_wood", 1.0 + 1.1 * k + r.j(0.05), 1.7 + r.j(0.05), r.a(8)))
    if r.keep(0.6):
      objs.append(Obj("crate_wood", 1.0 + 1.1 * k + r.j(0.03), 1.7, r.a(8), z=0.355))
  for k in range(5):
    objs.append(Obj("box_cardboard", 1.5 + 0.9 * k + r.j(0.2), -1.4 + r.j(0.3), r.a(40)))
  objs += [Obj("hand_truck", 3.0 + r.j(0.3), -0.7 + r.j(0.1), r.a(40)),
           Obj("storage_cart", 5.4 + r.j(0.3), 0.7 + r.j(0.1), 90 + r.a(10)),
           Obj("propane_tank", 6.8, -2.3, 0), Obj("propane_tank", 7.1, -2.3, 0),
           Obj("crate_plastic", 6.3 + r.j(0.2), -0.9 + r.j(0.2), r.a(30))]
  sc.objects = objs
  sc.people = [(3.9 + r.j(0.3), 0.7 + r.j(0.1)), (6.2 + r.j(0.3), -0.45 + r.j(0.1))]
  return sc


def school_classroom(r: _Rng) -> Scene:
  sc = Scene("school_classroom", "school", r.seed, floor=r.pick("linoleum", "terrazzo"))
  sc.boxes = _room(-1.5, 7.5, -3.0, 3.0, r.pick("plaster_white", "painted_plaster"))
  objs = []
  for x in (1.4, 2.8, 4.2):
    for y in (-2.0, -1.05, 1.05, 2.0):
      if not r.keep(0.9):
        continue
      objs.append(Obj("school_desk", x + r.j(0.05), y + r.j(0.05), 0 + r.a(6)))
      chair_out = 0.0 if r.keep(0.7) else 0.2
      objs.append(Obj("school_chair", x - 0.66 - chair_out + r.j(0.05), y + r.j(0.08), 0 + r.a(15)))
  objs += [Obj("teacher_desk", 6.3, 1.6, 180), Obj("office_chair", 6.9 + r.j(0.2), 1.5 + r.j(0.2), 180 + r.a(40)),
           Obj("bookshelf_worn", 6.8, -2.6, 90), Obj("projector_screen", 7.2, 0.0, 180),
           Obj("trash_can", 6.0, -2.6, -90)]
  sc.objects = objs
  sc.people = [(2.8 + r.j(0.3), 0.55 + r.j(0.1)), (5.2 + r.j(0.3), -0.6 + r.j(0.15))]
  return sc


def school_hallway(r: _Rng) -> Scene:
  sc = Scene("school_hallway", "school", r.seed, floor=r.pick("terrazzo", "linoleum"))
  wall = r.pick("plaster_white", "painted_plaster")
  sc.boxes = _room(-1.5, 7.5, -1.5, 1.5, wall)
  color = r.pick("rgba:0.2,0.35,0.6", "rgba:0.65,0.15,0.15", "rgba:0.25,0.45,0.3")
  for x in np.arange(-1.2, 7.4, 0.38):             # locker banks (0.38 m wide, 0.3 m deep, 1.8 m tall)
    sc.boxes.append(Box((float(x), 1.33, 0.9), (0.18, 0.15, 0.9), color, name=f"locker_{x:.2f}"))
  sc.objects = [
    Obj("trash_can", 2.2 + r.j(0.3), -1.2, -90),
    Obj("wet_floor_sign", 4.0 + r.j(0.5), -0.8 + r.j(0.1), r.a(180)),
    Obj("display_shelves", 6.0, -1.28, 0),
  ]
  if r.keep(0.6):
    sc.objects.append(Obj("crate_plastic", 5.0 + r.j(0.3), 0.95, r.a(30)))
  sc.people = [(1.6 + r.j(0.3), 0.85), (3.4 + r.j(0.3), -0.75 + r.j(0.1)), (5.6 + r.j(0.3), 0.55 + r.j(0.1))]
  sc.extent = (-1.5, 7.5, -1.5, 1.5)
  sc.cam_elevation = -62.0
  return sc


def school_cafeteria(r: _Rng) -> Scene:
  sc = Scene("school_cafeteria", "school", r.seed, floor=r.pick("terrazzo", "floor_tiles"))
  sc.boxes = _room(-1.5, 7.5, -3.0, 3.0, r.pick("plaster_white", "painted_plaster"))
  objs = []
  for side in (-1, 1):
    for tx_ in (1.9, 5.0):
      objs.append(Obj("dining_table", tx_ + r.j(0.1), side * (2.05 + r.j(0.05)), -90))
    for dx in (-0.5, 0.5, 2.6, 3.6):
      if r.keep(0.8):
        objs.append(Obj("plastic_chair", 1.9 + dx + r.j(0.1), side * (1.15 + r.j(0.1)), 90 * side + r.a(30)))
  objs += [Obj("coffee_cart", 6.6, 2.3, -90), Obj("trash_can", 6.6, -1.0 + r.j(0.2), -90),
           Obj("trash_can", 0.0, 1.1, -90), Obj("metal_stool", 5.8 + r.j(0.3), 0.8 + r.j(0.1), 0)]
  sc.objects = objs
  sc.people = [(2.0 + r.j(0.3), 0.7 + r.j(0.1)), (4.0 + r.j(0.3), -0.6 + r.j(0.1)), (6.0 + r.j(0.3), -0.4)]
  return sc


def _street(r: _Rng, sc: Scene) -> None:
  """3 m sidewalk (y in [-1.5, 1.5]) at z = 0, 0.15 m curb down to the road (terrain at z = -0.15),
  building facade at y = 1.6."""
  sc.floor, sc.floor_z, sc.outdoor = "asphalt", -0.15, True
  sc.boxes = [Box((3.0, 0.0, -0.075), (5.0, 1.5, 0.075), r.pick("pavement", "brick_pavement"),
                  name="terrain_sidewalk"),
              Box((3.0, -1.56, -0.075), (5.0, 0.06, 0.075), "concrete_wall", name="terrain_curb"),
              Box((3.0, 1.66, 2.0), (5.0, 0.1, 2.15), r.pick("brick_wall", "concrete_wall"))]
  sc.extent = (-2.0, 8.0, -4.0, 2.0)


def sidewalk_street(r: _Rng) -> Scene:
  sc = Scene("sidewalk_street", "sidewalk", r.seed, floor="asphalt")
  _street(r, sc)
  sc.objects = [
    Obj("street_lamp", 1.8 + r.j(0.3), -1.25, 90),
    Obj("fire_hydrant", 3.9 + r.j(0.3), -1.2, 90),
    Obj("trash_can", 5.4 + r.j(0.3), -1.15, -90),
    Obj("bench", 3.0 + r.j(0.3), 1.2, -90),
    Obj("utility_box", 6.6 + r.j(0.2), 1.25, -90),
    Obj("parked_car", 4.2 + r.j(0.5), -2.75, 0, z=-0.15),
  ]
  sc.people = [(3.4 + r.j(0.3), 0.7 + r.j(0.15)), (5.9 + r.j(0.3), -0.55 + r.j(0.15))]
  return sc


def sidewalk_cafe(r: _Rng) -> Scene:
  sc = Scene("sidewalk_cafe", "sidewalk", r.seed, floor="asphalt")
  _street(r, sc)
  objs = []
  for k in range(3):
    if r.keep(0.85):
      objs.append(Obj("cafe_set", 1.0 + 2.1 * k + r.j(0.15), 1.05 + r.j(0.05), r.a(8)))
  objs += [Obj("plastic_chair", 2.0 + r.j(0.3), 0.6 + r.j(0.05), 90 + r.a(40)),
           Obj("stroller", 3.6 + r.j(0.3), -0.8 + r.j(0.05), r.a(10)),
           Obj("bicycle", 5.8 + r.j(0.3), -1.2, 0),
           Obj("street_lamp", 7.3, -1.25, 90),
           Obj("shopping_cart", 7.0 + r.j(0.3), 0.6 + r.j(0.2), 180 + r.a(40))]
  sc.objects = objs
  sc.people = [(4.45 + r.j(0.1), -0.85 + r.j(0.05)), (2.6 + r.j(0.3), 0.6 + r.j(0.1)), (5.2 + r.j(0.3), 0.5)]
  return sc


def sidewalk_construction(r: _Rng) -> Scene:
  sc = Scene("sidewalk_construction", "sidewalk", r.seed, floor="asphalt")
  _street(r, sc)
  objs = [Obj("road_barrier", 3.0 + 1.9 * k + r.j(0.05), -0.8 + r.j(0.05), -90) for k in range(2)]
  objs += [Obj("wet_floor_sign", 2.0 + r.j(0.2), -0.6 + r.j(0.2), r.a(180)),
           Obj("drum_steel", 4.5 + r.j(0.3), 1.2, 0),
           Obj("hand_truck", 6.2 + r.j(0.3), 1.1, -90 + r.a(30)),
           Obj("utility_box", 1.0, 1.25, -90),
           Obj("fire_hydrant", 7.2, -1.2, 90)]
  if r.keep(0.7):
    objs.append(Obj("shopping_cart", 2.4 + r.j(0.3), 0.9 + r.j(0.15), r.a(60)))
  sc.objects = objs
  sc.people = [(3.8 + r.j(0.4), 0.55 + r.j(0.1)), (6.6 + r.j(0.3), 0.3 + r.j(0.1))]
  return sc


# ---------------------------------------------------------------------------------------------------
# overlap resolution: separate oriented 2D footprints (separating-axis test), walls/people stay put
# ---------------------------------------------------------------------------------------------------

_META: dict[str, dict] = {}


def _extents(asset: str) -> np.ndarray:
  if CATALOG[asset].source == "procedural":
    return np.array([0.68, 0.68, 1.15])
  if asset not in _META:
    _META[asset] = json.loads((OBJ_DIR / asset / "meta.json").read_text())
  return np.asarray(_META[asset]["extents"])


def _footprint(o: Obj) -> tuple[np.ndarray, np.ndarray, float, float]:
  """center, axes (2x2 rows), half extents, z range."""
  e = _extents(o.asset)
  yaw = np.deg2rad(o.facing + (0.0 if CATALOG[o.asset].source == "procedural" else 90.0))
  c, s = np.cos(yaw), np.sin(yaw)
  return np.array([o.x, o.y]), np.array([[c, s], [-s, c]]), e[:2] / 2, (o.z, o.z + e[2])


def _mtv(ca, Aa, ha, cb, Ab, hb):
  """Minimum translation (applied to a) separating two oriented rectangles, or None."""
  best, axis_best = np.inf, None
  d = ca - cb
  for ax in (*Aa, *Ab):
    ra = np.sum(ha * np.abs(Aa @ ax))
    rb = np.sum(hb * np.abs(Ab @ ax))
    ov = ra + rb - abs(d @ ax)
    if ov <= 0:
      return None
    if ov < best:
      best, axis_best = ov, ax * np.sign(d @ ax if abs(d @ ax) > 1e-9 else 1.0)
  return axis_best * best


def resolve_overlaps(sc: Scene, margin: float = 0.03, iters: int = 60) -> int:
  fixed = []
  for b in sc.boxes:
    if b.collide and b.center[2] - b.half[2] < 1.5 and b.center[2] + b.half[2] > 0.02:
      fixed.append((np.array(b.center[:2]), np.eye(2), np.array(b.half[:2]), (-1.0, 9.0)))
  for px, py in sc.people:
    fixed.append((np.array([px, py]), np.eye(2), np.array([PERSON_R, PERSON_R]), (0.0, PERSON_H)))
  # keep the walking corridor clear: |y| < CORRIDOR_HALF along the route (people may stand at its edge)
  fixed.append((np.array([3.25, 0.0]), np.eye(2), np.array([3.75, CORRIDOR_HALF]), (-1.0, 9.0)))
  moved = 0
  for _ in range(iters):
    any_overlap = False
    fps = [_footprint(o) for o in sc.objects]
    for i, o in enumerate(sc.objects):
      ci, Ai, hi, zi = fps[i]
      others = [(f, False) for f in fixed] + [(fps[j], True) for j in range(len(fps)) if j != i]
      for (cj, Aj, hj, zj), movable in others:
        if zi[1] <= zj[0] + 1e-3 or zj[1] <= zi[0] + 1e-3:
          continue                                 # different heights (stacked / on top)
        t = _mtv(ci, Ai, hi + margin / 2, cj, Aj, hj + margin / 2)
        if t is None:
          continue
        any_overlap = True
        step = t * (0.5 if movable else 1.0)
        o.x, o.y = o.x + float(step[0]), o.y + float(step[1])
        ci = ci + step
        moved += 1
    if not any_overlap:
      break
  return moved


LAYOUTS = {f.__name__: f for f in (house_living, house_dining, house_hallway, factory_aisle, factory_workcell,
                                   factory_loading, school_classroom, school_hallway, school_cafeteria,
                                   sidewalk_street, sidewalk_cafe, sidewalk_construction)}


def make_scene(name: str, seed: int = 0) -> Scene:
  sc = LAYOUTS[name](_Rng(seed))
  resolve_overlaps(sc)
  return sc
