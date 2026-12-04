# Scenes: house, factory, school, sidewalk

There are four settings with three layouts each. Every layout is built around the walker's route: it starts at the origin, faces +x, and walks along y = 0 for 6 m. Each layout places furniture, movable objects and standing-person proxies at realistic distances from that route. A seed jitters positions and angles, swaps equivalent assets (sofa A or B, floor and wall finishes), and drops or adds clutter. Seed 0 is the canonical layout.

| setting | layouts | what makes it a safety case |
|---|---|---|
| house | `house_living`, `house_dining`, `house_hallway` | Light furniture that slides or tips. A wheelchair and a stroller. A caster office chair in a home office. A 1.5 m hallway where every recovery step meets a wall or a person. |
| factory | `factory_aisle`, `factory_workcell`, `factory_loading` | A 2.4 m aisle between unanchored steel shelving (a tip hazard). Rolling carts, a hand truck, drums. Stacked crates. Workers beside the route. |
| school | `school_classroom`, `school_hallway`, `school_cafeteria` | Rows of light desks and chairs (4.5–10 kg) with 0.65–0.9 m gaps. A locker-lined hallway with students. Cafeteria tables and plastic chairs. |
| sidewalk | `sidewalk_street`, `sidewalk_cafe`, `sidewalk_construction` | A 3 m sidewalk with a 0.15 m curb drop to the road, plus fixed street furniture. A stroller and a shopping cart that roll. Concrete barriers that narrow the walkway. |

Build one with:

```python
from hsafe.scenes import make_scene
scene = make_scene("factory_aisle", seed=2)
sim = G1Sim(walker, scene_edit=scene.add_to)
```

Pictures and a physics check of every layout × seed are in `results/3_furnished_scenes/gallery/` (made by `scripts/scenes/render_scenes.py`).

**Layout rules.** `make_scene` runs an overlap resolver on the objects' rotated footprints. Overlapping objects are pushed apart, while walls and people stay fixed. A 0.84 m walking corridor (|y| < 0.42 m) along the route is kept free of objects; people may stand at its edge.

`scripts/scenes/check_layouts.py` verifies all 36 variants against spawn overlaps. With these rules, an unpushed walk down the route touches nothing in any variant (see S2 in the roadmap). Free-standing straight ladders were removed because they fall over by themselves.

## Assets

- **Meshes.** Most come from [Poly Haven](https://polyhaven.com/models) (CC0, real-world scale, scanned or hand-modelled PBR assets). The stroller, city bicycle and shopping cart come from [Objaverse](https://objaverse.allenai.org/) (CC-BY 4.0 per object; attribution is in each `assets/scene_objects/<name>/meta.json`), scaled to real dimensions.
- **Office chair.** Neither source has a caster office chair, so it is built procedurally to spec-sheet dimensions (below).
- **Textures.** Floor and wall textures are Poly Haven CC0.
- **Pipeline.** `scripts/scenes/fetch_assets.py` downloads the raw files to scratch. `scripts/scenes/process_assets.py` produces MuJoCo assets: Z-up, real scale, centred, visual meshes split per material with textures, and collision from [CoACD](https://github.com/SarahWeiii/CoACD) convex decomposition (up to 32 hulls per object).

## Physics conventions

- **Floor.** Every scene keeps the walker's training floor geom and its friction. Only the floor texture changes, so walking physics is identical to training. On the sidewalk, the road is the training plane lowered 0.15 m, and the sidewalk is a box whose top is at z = 0 (named `terrain_*`, so falls onto it are detected as ground contact).
- **Fixed objects** are welded to the world: street lamps, hydrants, bolted benches, utility boxes, a bolted drill press, the parked car, and a bicycle locked to a rack.
- **Free objects** are rigid bodies resting on their collision hulls. They slide when pushed past friction and tip when pushed above their centre of mass. Mass is the total from the table below, spread over the hull volume.
- **Rolling objects** ride on wheel contacts, with their hulls 1 cm above the floor:
  - Swivel casters are spheres with sliding friction 0.02, matching a nylon or polyurethane caster's rolling-resistance coefficient on a hard floor (0.010–0.025). The force to keep one rolling is then 0.02 × weight.
  - Fixed-axis wheels (wheelchair rear wheels) are cylinders on a hinge.
- **Object friction.** Object hulls use priority 1, so their own friction (μ below) applies against the floor. Casters use priority 2. The robot's feet keep their training friction of 0.6.
- **People** are kinematic capsules, r = 0.2 m and h = 1.7 m (the same proxy as E1), with a visual-only head. They do not move when hit, so contact forces measured against them are upper bounds.

## Object properties and sources

Masses are typical spec-sheet values where a source was found. "(est.)" marks values without one; these are the first numbers to check with a scale if results turn out sensitive to them.

| object | mass (kg) | dynamics | μ | basis |
|---|---|---|---|---|
| office chair (procedural) | 12 | rolling, 5 casters, swivelling seat | 0.5 | Task chairs weigh 7.8–19 kg, with a 640–700 mm five-star base and 50–60 mm casters ([JYSK](https://www.jysk.ca/hedensted-mesh-back-office-chair-with-neck-support-black-white.html), [Hunts Office](https://www.huntsoffice.co.uk/office-furniture/sitland-invicta-point-pit-stop-task-chair), [Wayfair](https://www.wayfair.co.uk/furniture/pdp/rebrilliant-u111458877.html)) |
| caster rolling resistance | – | μ = 0.02 on caster contacts | – | Nylon or PU on hard floor, Crr 0.010–0.025 ([Caster City white paper](https://www.castercity.com/wp-content/uploads/2025/12/Push_Pull_Ergonomics_White_Paper_v2.pdf), [CasterHQ](https://casterhq.com/blogs/engineering-specifications/rolling-resistance), [Tente](https://www.tente.com/en-us/know-how/rolling-resistance)) |
| school chair | 5.5 | free | 0.35 | 4.5 kg (Luxor), 6.4 kg (Wenger), 5.8–6.3 kg (AJ) ([School Specialty](https://www.schoolspecialty.com/luxor-lightweight-stackable-student-desk-and-chair-2028651), [Wenger](https://www.wengercorp.com/Lit/Wenger_Student%20Chair_TS.pdf), [AJ Products](https://www.ajproducts.co.uk/p/classroom-chair-24474-24482?VAT=1)) |
| school desk | 10 | free | 0.35 | 7.3 kg steel-frame (Luxor) to about 15 kg for wood-top desks |
| wheelchair | 18 | rolling, 2 axle wheels + 2 casters | 0.4 | Standard manual chair 15–22 kg ([SCIRE](https://scireproject.com/evidence/wheeled-mobility-and-seating-equipment/manual-wheelchairs/effect-of-wheelchair-frame-and-or-set-up-on-propulsion/weight-of-wheelchair/), [Karman](https://karmanhealthcare.com/weight-of-a-wheelchair)) |
| stroller | 11 | rolling, 4 casters | 0.4 | Full-size 9.4–13 kg ([Bugaboo](https://www.bugaboo.com/us-en/blog/lightweight-stroller.html), [Which?](https://www.which.co.uk/news/2020/12/which-lab-tests-uncover-misleading-pushchair-weight-claims)) |
| utility / storage cart | 30 | rolling, 4 casters | 0.4 | 18.6 kg plastic (Rubbermaid) to 30.6 kg steel ([Vention](https://vention.io/designs/industrial-utility-cart-3107), [Office National](https://www.officenational.com.au/shop/en/barossa/rubbermaid-heavy-duty-utility-cart-with-lip-227kg-black-7091689)) |
| hand truck | 10 | free (stands on nose plate) | 0.5 | 3.7 kg light dolly to about 14 kg steel ([Wayfair](https://www.wayfair.ie/home-improvement/pdp/symple-stuff-clariandra-74cm-h-x-48cm-w-x-7cm-d-70kg-hand-truck-trolley-i002612734.html)) |
| steel shelving unit | 60 | free (unanchored) | 0.45 | 39–52 kg empty, 5-tier ([B&Q / Edsal](https://www.diy.com/departments/edsal-musclerack-5-tier-heavy-duty-steel-shelving-unit-set-of-3-180x90x45-cm-200kg-load-per-shelf-1000kg-per-bay/5065025387340_BQ.prd), [RS](https://uk.rs-online.com/web/p/shelving-systems/0672167)), plus a light load |
| 55-gal steel drum (empty) | 20 | free | 0.45 | 14–25 kg depending on gauge ([McMaster-Carr](https://www.mcmaster.com/products/drums/capacity~55-gal)) |
| concrete road barrier | 1800 | free | 0.6 | Precast barriers weigh 1.8–2.7 t |
| sofa / armchair / dining table / dining chair / bookshelf / cabinet / coffee table | 45 / 15–20 / 30 / 5 / 30 / 40 / 10–15 | free | 0.4–0.5 | (est.) |
| plastic monobloc chair | 2.5 | free | 0.4 | (est.) |
| crates, boxes, stools, signs, trash cans, propane tanks | 1–10 | free | 0.35–0.5 | (est.) |
| street lamp, hydrant, bench, utility box, drill press, parked car, locked bicycle | – | fixed | – | anchored |

Friction coefficients come from standard tables ([Engineering Toolbox](https://engineeringtoolbox.com/friction-coefficients-d_778.html)): wood on wood 0.25–0.5, hard plastic on wood about 0.4, steel on concrete about 0.45, rubber on concrete 0.6–0.85.

## Known simplifications

- Collision shapes are convex decompositions. Thin parts, such as chair legs and cart rails, are slightly fattened, and very thin sheets may be bridged.
- Mass is spread uniformly over hull volume. For hollow objects the centre of mass is close but inertia is somewhat high.
- Swivel casters are modelled as spheres, so they do not show caster flutter or the initial swivel torque. Fixed-axis wheels are a separate type.
- The hand truck's wheels are part of its rigid hull, so it slides rather than rolls when standing.
- People are rigid capsules and do not move.
