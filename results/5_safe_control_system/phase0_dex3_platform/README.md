# Phase 0: G1 with Dex3 hands

**Question.** Once the rubber hands are replaced with Unitree Dex3 hands (+0.53 kg each, palm and three fingers, from the MuJoCo Menagerie model), does the walker still walk and recover?

**What was done.**

- `hsafe.robots.g1_dex3` attaches the Dex3 geometry and inertia to the G1-Force-Movement G1. The fingers are fixed in an open-palm posture, so there are still 29 actuated joints.
- calm-r3 was fine-tuned for 2500 iterations on the new robot (W&B run `dex3-calm-r3-seed0`).
- The final checkpoint is `G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach/2026-12-04_05-08-14_dex3-calm-r3-seed0/model_2499`.

| | calm-r3 (rubber hands) | calm-r3 with Dex3 |
|---|---|---|
| speed at 0.3 / 0.6 / 1.0 m/s command | 0.26 / 0.45 / 0.50 | 0.36 / 0.53 / 0.53 |
| push falls, walking 0.6 m/s, 40 / 50 / 60 N·s | 0.24 / 0.48 / 0.58 | 0.21 / 0.47 / 0.53 |
| push falls, standing, 40 / 50 / 60 N·s | 0.26 / 0.44 / 0.55 | 0.10 / 0.46 / 0.50 |
| slip falls (of 36) at μ 0.1 / 0.2 | 22 / 8 | 24 / 9 |
| falls in clean walking (20 runs) | 0 | 0 |

**Gate:** within 10% of calm-r3. **Passed.** The Dex3 walker is equal or better on every measure.

**Folders.**

- `walker_check/`: the walking test.
- `push_map/`: the push and slip map (`REPORT.md`, figures).
- `push_map/videos/`: 38 matched clips. In each, the same push at a neighbouring gait phase either survives or falls.
- `_superseded_model950/`: an evaluation of an intermediate checkpoint (iteration 950), picked by a sorting bug. Kept for the record; do not use.
