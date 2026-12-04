# INVALID RUN: do not use these numbers

The trained policies fall in 100% of benchmark scenarios. Training degenerated: from early iterations, episodes lasted about 0.5 s.

**Cause: reward balance.**

- Average per-step reward was negative (−5.1 at the end).
- Large, frequent pushes made the per-step penalties unavoidable: recovery time, impact, object motion, and smoothness at calm-r3 levels.
- Ending the episode cost only a one-off −4 (−200 × dt).
- So PPO learned that falling quickly is cheapest.

**Side effects.**

- Objects are placed 0.3–1.0 s into an episode, so they rarely appear in the videos: the robot has fallen and reset by then.
- The `object_disp_m` metric is corrupted by resets, which park objects 40 m away.

**Kept for the record.** `walker_baseline/` (the untrained Dex3 walker) is the only valid row: falls 17%, supported recoveries 9%.

**What changes next:** see `docs/COMPLIANCE_PLAN.md`.
