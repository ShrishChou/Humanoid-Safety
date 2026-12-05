# Compliance stage 1 (C1): yield to forces on open floor like a commanded spring–damper

> **Correction (2026-12-05).** The compliance-trained walkers (C1, C2b, C3) do not walk. Every one pins all five limb stiffness scales at the 0.3 floor and stays roughly in place under a 0.4 m/s command (−0.14 to +0.13 m/s, checked in mjlab and in the CPU harness). So the gains reported below (fewer falls, fewer person hits) came from a soft robot standing roughly in place, not from compliant walking. The benchmark here did not detect this. The "offset error" metric mixes falling behind the task path with yielding to the push. See `results/6_safety_layer/s0/README.md`: from identical states the soft response is still the largest safety lever, but it has to be bounded in time.

**Question.** When pushed, does the robot move with the force the way a commanded mass–spring–damper would (stiffness K = 0, 100, 300 N/m), without falling (robot safety) and without erratic motion (people safety)?

**Setup.**
- G1 with Dex3 hands (fingers fixed open). Privileged true force.
- The admittance outer loop turns the push into a reference offset `x_ref`; the policy tracks `v_task + ẋ_ref`.
- Benchmark: `scripts/compliance_eval.py`, 90 fixed scenarios:
  - K ∈ {0, 100, 300};
  - torso impulse 20 / 35 N s, torso push 60 / 120 N for 3 s, right-hand pull 40 N for 3 s;
  - directions left / front / back;
  - standing or walking at 0.4 m/s.

## Results (single eval seed; run-to-run noise about ±4 points on "went down")

| walker | went down | damage | offset error (m) | give, reference / actual (m) | action rate (legs / waist / arms) |
|---|---|---|---|---|---|
| `walker_admittance_loop`: Dex3 calm walker in the loop, untrained for it | 0.32 | 0.01 | 2.38 | 0.48 / 4.42 | 0.36 (0.45 / 0.39 / 0.25) |
| `c1`: trained in the loop, 3000 iterations | 0.08 | 0.00 | 1.27 | 0.49 / 2.35 | 0.47 (0.58 / 0.52 / 0.32) |

By disturbance (baseline → C1):

| disturbance | went down | actual give (m) | action rate |
|---|---|---|---|
| push 60 N | 0.39 → 0.11 | 7.8 → 2.6 | 0.39 → 0.42 |
| push 120 N | 1.00 → 0.22 | 6.7 → 5.2 | 0.67 → 0.54 |
| hand pull 40 N | 0.22 → 0.06 | 5.7 → 1.7 | 0.32 → 0.40 |
| impulse 20 N s | 0 → 0 | 0.73 → 0.84 (reference 0.09) | 0.20 → 0.44 |
| impulse 35 N s | 0 → 0 | 1.15 → 1.42 (reference 0.16) | 0.23 → 0.53 |

## What we learned

- **Sustained forces: much safer.**
  - Falls drop from 32% to 8%, with no damage events.
  - The robot gives way far less wildly: 2.6 m instead of 7.8 m under 60 N.
  - The baseline walker treats the admittance command as "walk away", accelerates, and falls (top row of the frame strip in `videos/`).
- **Impulses: worse.**
  - C1 over-steps (0.84 m against a 0.09 m reference), and its joint-target rate doubles.
  - The extra motion is spread over legs, waist and arms. It is not arm flailing alone.
- **Cause: the tracking reward.**
  - `exp(-(e/0.15)^2)` is essentially zero once the error exceeds about 0.35 m.
  - At C1's typical errors, the policy got no signal for following the reference, only for staying up.
  - So a 0.7 m over-step after a shove cost it nothing.
- **Fix (applied from C2b on).**
  - Two-kernel tracking: half the narrow Gaussian, half `exp(-e/0.6)`.
  - Smoothness weights raised (CALM_SCALE 3 → 5).
  - C2 was restarted with this; the first C2 run (cancelled at 14 min) used the old reward.

## Files

- `*/rows.json`: per-scenario metrics.
- `*/videos/`: K = 0 / 300, walking at 0.4 m/s:
  - impulse 35 N s from the left;
  - push 60 N from the front;
  - push 120 N from the left;
  - hand pull 40 N from the front.
- `c1/videos/train/`: training rollouts.
- Summary tables: `python scripts/compliance_report.py results/5_safe_control_system/compliance_stage1/*`.
