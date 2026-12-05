# Compliance stage 3 (C3): movable objects and a person behind them

> **Correction (2026-12-05).** The compliance-trained walkers (C1, C2b, C3) do not walk. Every one pins all five limb stiffness scales at the 0.3 floor and stays roughly in place under a 0.4 m/s command (−0.14 to +0.13 m/s, checked in mjlab and in the CPU harness). So the gains reported below (fewer falls, fewer person hits) came from a soft robot standing roughly in place, not from compliant walking. The benchmark here did not detect this. The "offset error" metric mixes falling behind the task path with yielding to the push. See `results/6_safety_layer/s0/README.md`: from identical states the soft response is still the largest safety lever, but it has to be bounded in time.

**Question.** With a wall, desk, box or caster chair in the push path, and a person behind the movable ones, does the robot yield without loading the person or shoving the object into them?

**Setup.**
- Stage 2 plus a box (8 kg ± mass randomization) and a caster chair (μ 0.02).
- A person proxy (soft-contact capsule) stands behind the box or chair in 40% of episodes.
- C3 = C2b fine-tuned for 3000 iterations; trained after the env-origin parking fix, with zero NaN terminations.
- Benchmark: 150 scenarios, pushes from the left.

| walker | person > 140 N | damage | went down | offset error (m) | object shoved (m) | action rate |
|---|---|---|---|---|---|---|
| `walker_admittance_loop` | 0.25 | 0.05 | 0.12 | 1.09 | 1.13 | 0.30 |
| `c3` | 0.11 | 0.01 | 0.04 | 0.59 | 0.53 | 0.37 |

Under a 35 N s impulse and a 120 N push, the person is still loaded above 140 N in 23% of those scenarios.

## Caveat: these scenarios are artificial

The object is teleported in at the moment of the push, beside a robot that keeps walking forward. So these numbers say little about using objects that are already in the world. See `docs/SAFETY_LAYER.md`, step S0. C4 is on hold until the scenarios are fixed.
