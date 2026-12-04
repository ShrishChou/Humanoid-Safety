# 3. Furnished scenes

**Question.** What happens in realistic environments with real furniture, rolling objects and people?

- `gallery/`: 4 settings (house, factory, school, sidewalk) × 3 layouts × 3 seeds.
  - Each scene has four pictures: overview, top view, robot-eye and side.
  - Each setting has a contact sheet.
  - `qa.json` holds the physics check.
  - Sources for assets and masses are in `docs/SCENES.md`.
- `push_benchmark/`: S2. The walker follows the route; lateral pushes of 20/30 N·s every 1 s along it; nominal vs learned supervisor.
- `push_benchmark_v1_supervisor_bug/`: the first S2 run, in which the supervisor silently did nothing because of an out-of-range input. Kept for the record.

**Results** (pushed branches):

| | robot hits person > 280 N |
|---|---|
| nominal | 6.5% |
| supervisor | 4.7% |

- The supervisor is better in 9 of 12 layouts.
- Falls are mostly at the sidewalk curb.
- Objects shoved into people: carts, a stroller, café chairs.

**Videos.** `push_benchmark/videos/` has 22 side-by-side clips, nominal on the left and supervisor on the right: worst person hits, objects pushed into people, and falls. File names give scene, push and the supervisor's choice.
