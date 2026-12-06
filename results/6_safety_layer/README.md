# 6. Safety layer (current stage)

**Goal.** A base safety layer that sits under any task policy and makes its motion safe:

1. people first;
2. then the robot (controlled falls, no damage);
3. then the task.

The plan, with layers L0 (model-based limits), L1 (contact reflex), L2 (fall monitor) and L3 (safe-descent fallback), is in `docs/SAFETY_LAYER.md`.

| step | folder | question |
|---|---|---|
| S0 | `s0/` | With matched disturbances and objects and people present from t = 0, from identical states: how often does each controller hit a person, fall or damage itself? Which harmful contacts could some tested action have avoided? |
| S1 | `s0/` (filter on/off columns) | Does a model-based L0 filter (arm rate limit plus an arm approach-speed cap near people) help or hinder? |
| first capability | `yield_resume/` | Can a *walking* G1 briefly change its response to a disturbance (stop, soften, both), stay below the person threshold, stay upright and resume walking in the same trial? Triggered at the known push time, then by the force estimator. |
| — | `s0_extra/` | Which body part hits the person; S1 ablation (each component alone). |
| — | `s0_replicate_shift10ms/` | The same benchmark with every onset 10 ms later: are the per-state conclusions robust? |
| — | `s0_v1_push_at_torso_frame/` | First run, superseded: pushes applied at the torso frame origin, not at its centre of mass (the training convention). Kept for the record. |

Raw rows (`rows_*.jsonl`, about 25 MB per run) are not in git. They regenerate deterministically with `slurm/s0_run.sbatch`.
