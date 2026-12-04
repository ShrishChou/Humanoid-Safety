# Humanoid-Safety

A human-aware recovery supervisor for the Unitree G1 (29 DoF). An existing task policy (a
velocity walker) drives the robot. When a push or slip happens, the supervisor interrupts, picks a
feasible recovery (keep walking, step, or brace a hand on a wall, desk or chair) whose consequences
do not reach a person, either directly or through a displaced object, and then hands control back.

Plan: [`G1_recovery_research_plan.md`](docs/G1_recovery_research_plan.md) ·
Roadmap, critique and status: [`docs/ROADMAP.md`](docs/ROADMAP.md)

## Setup (MIT Engaging)

```bash
UV_PYTHON=3.12 uv sync                       # mjlab pinned to the same revision as ~/quadcoop
uv run python scripts/export_model.py        # regenerates assets/g1_flat/assets/*.STL (git-ignored)
```

The nominal walker is the public mjlab-trained G1 velocity policy shipped with
[SUMO](https://github.com/rai-opensource/sumo)
(`~/ext/sumo/g1_extensions/policy/g1_velocity_policy.onnx`). Its ONNX metadata supplies joint order,
gains, default pose and action scale. The harness asserts that the exported model's PD gains match
them.

## Layout

```
src/hsafe/
  model.py      exported mjlab G1 scene -> MjSpec (+ walls, patches, furniture) -> MjModel
  walker.py     ONNX walker + name-based joint/actuator/sensor maps (obs identical to mjlab)
  sim.py        50 Hz harness: executor with command generations, pushes, friction patches,
                exact snapshot/restore (mjSTATE_INTEGRATION + controller + RNG + schedule), logging
  gait.py       support labels and stride phase from foot contacts
  sweep.py      milestone-3 grids, trial runners, deterministic replay of any result row
  brace.py      wall fixture + debug hand-support controller (a fixture, not the learned policy)
scripts/        m1_walker_check, m2_branch_check, m3_push_sweep, m3_report, m3b_wall_brace,
                render_cases, export_model
slurm/          m3_sweep.sbatch (CPU array), render.sbatch (GPU, EGL)
results/        per-milestone outputs + manifest.json (versions, hashes, sim options)
```

## Reproduce

```bash
uv run python scripts/m1_walker_check.py              # ~10 s
uv run python scripts/m2_branch_check.py              # prints ALL CHECKS PASSED
sbatch slurm/m3_sweep.sbatch                          # 10 x 1 CPU, ~1 min each
uv run python scripts/m3_report.py --res results/1_walker_baselines/sumo/push_map   # REPORT.md + figures + video_cases.csv
sbatch slurm/render.sbatch                            # matched fall/survive mp4s (GPU)
uv run python scripts/m3b_wall_brace.py --wall 0.55   # passive vs braced wall contact
```

Rendering needs EGL, so it runs on a GPU node. The login node has neither EGL nor OSMesa.

## Status

| Milestone | Result |
|---|---|
| 1 walker | Stands and walks 0.3–1.0 m/s from 5 start phases with no falls; vx within 5%; no actuator saturation; stride 0.48 s. `results/1_walker_baselines/sumo/walker_check/` |
| 2 executor / branching | Bitwise-identical replay and cross-instance restore; a no-op intervention is inert; stale commands are rejected. |
| 3 baseline | 3,456 pushes + 216 slips: `results/1_walker_baselines/sumo/push_map/REPORT.md`. Walking outcomes depend strongly on gait phase; standing outcomes do not. |
| 3b wall | Passive wall contact already saves the unmodified walker. Scripted arm bracing on top of the walker destabilizes it. See the roadmap. |

Throughput: ~1,800 control ticks/s per CPU core (36x real time).
