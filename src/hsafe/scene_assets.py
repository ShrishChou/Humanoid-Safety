"""Catalog of scene objects: where each mesh comes from and the physical properties we give it.

Meshes:
  polyhaven:<id>   CC0, real-world scale, https://polyhaven.com/a/<id>
  objaverse:<uid>  per-object Sketchfab license (all CC-BY 4.0 here), scaled to `size`
  procedural       built from primitives in hsafe.scenes (dimensions from spec sheets)

Physics (see docs/SCENES.md for sources):
  mass        total kg. Values are typical spec-sheet weights; "est." marks values without a found source.
  dynamics    fixed    welded to the world (bolted street furniture, appliances, building parts)
              free     6-DoF rigid body resting on its collision hulls (slides / tips)
              rolling  free body resting on wheels (see `wheels`), hulls lifted 1 cm
  mu          sliding friction of the object's hulls against the floor (and anything else)
  wheels      ((u, v, radius, kind), ...): u, v in [-1, 1] of the footprint half-extents;
              kind "caster" = swivel caster (sphere, mu = rolling-resistance coefficient 0.02),
              kind "axle"   = fixed-axis wheel (cylinder on a hinge about the body y axis)

Rolling resistance: nylon/polyurethane casters on hard floor Crr ~ 0.010-0.025, so a caster contact
with sliding friction 0.02 reproduces the force needed to keep it rolling (Crr x W).
"""

from __future__ import annotations

from dataclasses import dataclass, field

CASTERS4 = ((-0.85, -0.85, 0.04, "caster"), (-0.85, 0.85, 0.04, "caster"),
            (0.85, -0.85, 0.04, "caster"), (0.85, 0.85, 0.04, "caster"))


@dataclass(frozen=True)
class AssetSpec:
  name: str
  source: str
  mass: float
  mass_note: str
  dynamics: str = "free"
  mu: float = 0.4
  wheels: tuple = ()
  size: tuple | None = None          # target bbox (x, y, z) m for unscaled sources
  yaw_deg: float = 0.0               # rotate so the object's front faces +x after import
  license: str = "CC0"
  tags: tuple = field(default_factory=tuple)


A = AssetSpec
CATALOG: dict[str, AssetSpec] = {a.name: a for a in [
  # ---------------- house ----------------
  A("sofa", "polyhaven:Sofa_01", 45, "3-seat sofa 35-60 kg (est.)", mu=0.5, tags=("house",)),
  A("sofa_b", "polyhaven:sofa_02", 45, "3-seat sofa (est.)", mu=0.5, tags=("house",)),
  A("armchair", "polyhaven:ArmChair_01", 20, "upholstered armchair (est.)", mu=0.5, tags=("house",)),
  A("armchair_modern", "polyhaven:modern_arm_chair_01", 15, "(est.)", mu=0.5, tags=("house",)),
  A("coffee_table", "polyhaven:CoffeeTable_01", 15, "wood coffee table (est.)", tags=("house",)),
  A("coffee_table_round", "polyhaven:coffee_table_round_01", 10, "(est.)", tags=("house",)),
  A("dining_table", "polyhaven:dining_table", 30, "solid-wood dining table 25-40 kg (est.)", tags=("house",)),
  A("dining_chair", "polyhaven:dining_chair_02", 5, "wood dining chair 4-6 kg (est.)", tags=("house",)),
  A("wooden_chair", "polyhaven:WoodenChair_01", 5, "(est.)", tags=("house", "school")),
  A("bar_stool", "polyhaven:bar_chair_round_01", 6, "(est.)", mu=0.35, tags=("house",)),
  A("side_table", "polyhaven:side_table_01", 5, "(est.)", tags=("house",)),
  A("nightstand", "polyhaven:ClassicNightstand_01", 12, "(est.)", tags=("house",)),
  A("ottoman", "polyhaven:Ottoman_01", 8, "(est.)", mu=0.5, tags=("house",)),
  A("bookshelf", "polyhaven:Shelf_01", 30, "2 m wood bookshelf, empty (est.)", tags=("house",)),
  A("cabinet", "polyhaven:modern_wooden_cabinet", 40, "(est.)", tags=("house",)),
  A("tv", "polyhaven:Television_01", 10, "(est.)", tags=("house",)),
  A("console_table", "polyhaven:ClassicConsole_01", 25, "(est.)", tags=("house",)),
  A("wheelchair", "polyhaven:wheelchair_01", 18, "standard manual wheelchair 15-22 kg (SCIRE, Karman)",
    dynamics="rolling", wheels=((-0.7, -0.95, 0.3, "axle"), (-0.7, 0.95, 0.3, "axle"),
                                (0.85, -0.8, 0.06, "caster"), (0.85, 0.8, 0.06, "caster")),
    tags=("house", "sidewalk")),
  A("office_chair", "procedural", 12, "task chair 7.8-19 kg, 640-700 mm base, 50-60 mm casters (spec sheets)",
    dynamics="rolling", tags=("house", "school", "factory")),
  # ---------------- factory ----------------
  A("shelves_steel", "polyhaven:steel_frame_shelves_01", 60, "5-tier steel unit 39-52 kg + light load",
    mu=0.45, tags=("factory",)),
  A("shelves_steel_b", "polyhaven:steel_frame_shelves_02", 60, "as above", mu=0.45, tags=("factory",)),
  A("metal_rack", "polyhaven:worn_metal_rack", 25, "(est.)", mu=0.45, tags=("factory",)),
  A("storage_cart", "polyhaven:industrial_storage_cart", 30, "steel utility cart 18.6-30.6 kg (Rubbermaid, Vention)",
    dynamics="rolling", wheels=CASTERS4, tags=("factory",)),
  A("tool_cart", "polyhaven:tool_cart", 25, "rolling tool cart (est.)", dynamics="rolling",
    wheels=CASTERS4, tags=("factory",)),
  A("tool_chest", "polyhaven:metal_tool_chest", 60, "(est.)", dynamics="rolling", wheels=CASTERS4,
    tags=("factory",)),
  A("hand_truck", "polyhaven:hand_truck", 10, "hand truck 3.7-14 kg (retail listings)", mu=0.5,
    tags=("factory", "sidewalk")),
  A("welding_cart", "polyhaven:portable_welding_cart", 35, "cart + welder (est.)", dynamics="rolling",
    wheels=CASTERS4, tags=("factory",)),
  A("drum_steel", "polyhaven:Barrel_01", 20, "empty 55-gal steel drum 14-25 kg", mu=0.45, tags=("factory",)),
  A("drum_b", "polyhaven:barrel_03", 20, "as above", mu=0.45, tags=("factory",)),
  A("crate_wood", "polyhaven:wooden_crate_01", 10, "(est.)", tags=("factory",)),
  A("crate_plastic", "polyhaven:plastic_crate_01", 2, "(est.)", mu=0.35, tags=("factory", "school")),
  A("box_cardboard", "polyhaven:cardboard_box_01", 3, "(est.)", mu=0.5, tags=("factory", "house")),
  A("plastic_container", "polyhaven:industrial_pastic_container", 5, "0.46 m plastic tub (est.)", mu=0.4,
    tags=("factory",)),
  A("generator", "polyhaven:portable_generator", 50, "(est.)", mu=0.6, tags=("factory",)),
  A("drill_press", "polyhaven:drill_press_01", 100, "bolted (est.)", dynamics="fixed", tags=("factory",)),
  A("propane_tank", "polyhaven:propane_tank", 9, "empty 20 lb tank ~8 kg (est.)", mu=0.45, tags=("factory",)),
  A("metal_stool", "polyhaven:metal_stool_01", 4, "(est.)", mu=0.4, tags=("factory", "school")),
  A("ladder", "polyhaven:ladder_sectioned_01", 8, "(est.)", mu=0.5, tags=("factory", "sidewalk")),
  A("wet_floor_sign", "polyhaven:WetFloorSign_01", 1, "(est.)", mu=0.4, tags=("factory", "school", "sidewalk")),
  # ---------------- school ----------------
  A("school_chair", "polyhaven:SchoolChair_01", 5.5, "student chair 4.5-6.4 kg (Luxor, Wenger, AJ)", mu=0.35,
    tags=("school",)),
  A("school_desk", "polyhaven:SchoolDesk_01", 10, "student desk 7.3 kg (Luxor) to ~15 kg wood-top", mu=0.35,
    tags=("school",)),
  A("plastic_chair", "polyhaven:plastic_monobloc_chair_01", 2.5, "monobloc 2.3-3 kg (est.)", mu=0.4,
    tags=("school", "sidewalk")),
  A("teacher_desk", "polyhaven:metal_office_desk", 35, "(est.)", tags=("school",)),
  A("bookshelf_worn", "polyhaven:wooden_bookshelf_worn", 30, "(est.)", tags=("school",)),
  A("display_shelves", "polyhaven:wooden_display_shelves_01", 25, "(est.)", tags=("school",)),
  A("projector_screen", "polyhaven:projector_screen", 6, "tripod screen; fixed (its tripod hulls are unstable)",
    dynamics="fixed", tags=("school",)),
  A("trash_can", "polyhaven:metal_trash_can", 8, "(est.)", mu=0.45, tags=("school", "sidewalk", "factory")),
  A("picnic_table", "polyhaven:wooden_picnic_table", 60, "(est.)", tags=("school", "sidewalk")),
  A("coffee_cart", "polyhaven:CoffeeCart_01", 80, "(est.)", dynamics="rolling", wheels=CASTERS4,
    tags=("school",)),
  # ---------------- sidewalk ----------------
  A("street_lamp", "polyhaven:street_lamp_01", 150, "anchored", dynamics="fixed", tags=("sidewalk",)),
  A("fire_hydrant", "polyhaven:fire_hydrant", 100, "anchored", dynamics="fixed", tags=("sidewalk",)),
  A("bench", "polyhaven:painted_wooden_bench", 40, "bolted", dynamics="fixed", tags=("sidewalk",)),
  A("street_seating", "polyhaven:modular_street_seating", 80, "bolted", dynamics="fixed", tags=("sidewalk",)),
  A("utility_box", "polyhaven:utility_box_01", 200, "anchored", dynamics="fixed", tags=("sidewalk",)),
  A("road_barrier", "polyhaven:concrete_road_barrier", 1800, "precast concrete barrier 1.8-2.7 t", mu=0.6,
    tags=("sidewalk",)),
  A("cafe_set", "polyhaven:outdoor_table_chair_set_01", 15, "(est.)", tags=("sidewalk",)),
  A("parked_car", "polyhaven:covered_car", 1400, "parked", dynamics="fixed", tags=("sidewalk",)),
  A("stroller", "objaverse:b8bc996da0834f19a7e8c001bbe60bb8", 11, "full-size stroller 9.4-13 kg (Bugaboo, Which?)",
    dynamics="rolling", wheels=CASTERS4, size=(0.85, 0.6, 1.05), license="CC-BY-4.0", tags=("sidewalk", "house")),
  A("bicycle", "objaverse:99d6dce2e49e4ba185ac108ab044524d", 16, "city bike 15-18 kg (est.)",
    dynamics="fixed", size=(1.8, 0.6, 1.05), license="CC-BY-4.0", tags=("sidewalk",)),
  A("shopping_cart", "objaverse:5770a906c5004041b65604126e71b620", 15, "steel shopping cart (est.)",
    dynamics="rolling", wheels=CASTERS4, size=(0.95, 0.55, 1.0), license="CC-BY-4.0", tags=("sidewalk",)),
]}

# floor/wall textures (Poly Haven, CC0)
TEXTURES = {
  "wood_floor": "wood_floor", "laminate": "laminate_floor", "plaster_beige": "beige_wall_001",
  "plaster_white": "white_plaster_02", "painted_plaster": "painted_plaster_wall",
  "concrete_painted": "concrete_floor_painted", "concrete_worn": "concrete_floor_worn_001",
  "factory_wall": "factory_wall", "corrugated": "corrugated_iron", "terrazzo": "terrazzo_tiles",
  "linoleum": "old_linoleum_flooring_01", "floor_tiles": "floor_tiles_06",
  "pavement": "concrete_pavement", "brick_pavement": "brick_pavement_02", "asphalt": "asphalt_02",
  "brick_wall": "brick_wall_001", "concrete_wall": "concrete_wall_001",
}
