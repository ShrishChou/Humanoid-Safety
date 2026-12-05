# Compliance stage 2 (C2): a wall or desk in the yield path

> **Correction (2026-12-05).** The compliance-trained walkers (C1, C2b, C3) do not walk. Every one pins all five limb stiffness scales at the 0.3 floor and stays roughly in place under a 0.4 m/s command (−0.14 to +0.13 m/s, checked in mjlab and in the CPU harness). So the gains reported below (fewer falls, fewer person hits) came from a soft robot standing roughly in place, not from compliant walking. The benchmark here did not detect this. The "offset error" metric mixes falling behind the task path with yielding to the push. See `results/6_safety_layer/s0/README.md`: from identical states the soft response is still the largest safety lever, but it has to be bounded in time.

**Question.** When the robot is pushed toward a wall or a desk, does it lean into it softly with its hands or forearms and settle, instead of stepping wildly, falling, or shoving the desk?

**Setup.**
- Stage-1 compliance, plus a wall (fixed) or a desk (22 kg ± mass randomization, μ 0.45) placed 0.35–1.0 m away in the push direction (p = 0.6), or nothing.
- The admittance reference freezes on support contact.
- Since commit `3fd17e0`, the task path also **pauses while the robot is braced** during a push (+1 s), so the walker holds the brace instead of walking on into the object.
- Benchmark: 90 scenarios = K ∈ {0, 100, 300} × 5 disturbances × {none, wall, desk} × {standing, 0.4 m/s}, all pushes from the left.

## Results (pause-while-braced rule; single eval seed)

| walker | went down | damage | offset error (m) | object shoved (m) | action rate (legs / waist / arms) |
|---|---|---|---|---|---|
| `walker_admittance_loop`: Dex3 calm walker, untrained for compliance | 0.08 | 0.03 | 0.97 | 1.05 | 0.28 (0.35 / 0.31 / 0.18) |
| `c2` (C2b run): C1 fine-tuned in stage 2 | 0.03 | 0.00 | 0.61 | 0.37 | 0.36 (0.46 / 0.39 / 0.24) |

Under a 120 N push the walker falls in 33% of scenarios with a damage event in 11%; C2b falls in 17% with no damage.

## Caveats

- **C2b was trained before the pause-while-braced fix.** It was rewarded for walking on while leaning on a desk. In `videos/K0_push120_left_desk_v0.4.mp4` it drives into the desk until the desk tips. Under the fixed rule it is only being evaluated, not retrained; C3 fine-tunes it under the fixed rule.
- **C2b is still jerkier than the plain walker** (0.36 vs 0.28). Raising smoothness weights (CALM_SCALE 3 → 5) and fixing the tracking kernel was not enough. Its exploration std grew to 0.7–1.0 rad per joint during training, which is high.
- The first C2 run (cancelled at 14 min) used the flat tracking kernel and is not reported.

## Files

- `*/rows.json`: per-scenario metrics.
- `*/videos/`: K = 0 / 300, walking, impulse 35 N s and push 120 N, wall and desk.
- `c2/videos/train/`: training rollouts.
