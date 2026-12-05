# 5. Safe whole-body control system (current stage)

**Goal.** A humanoid you can command to walk and to use its hands, and which reacts to forces safely:

- it senses what is pushing it and how (impulse, sustained, its own contact, slip);
- it absorbs small disturbances;
- it yields compliantly to sustained ones;
- when a force is too much, it braces with its hand, forearm or hip on something that can carry the load (a wall or desk, but not a light box or a caster chair);
- it never moves erratically, and never shoves objects into people;
- it returns to its task as fast as is safe.

The plan is in `docs/SAFE_CONTROL_SYSTEM.md`. Phases 2 and 3 framed the problem as recovery and are invalid; the compliance stages replace them (`docs/COMPLIANCE_PLAN.md`). Priority order everywhere: safety of people, then the robot (controlled, damage-free falls), then efficiency. Robot: G1 with Dex3 hands, in simulation.

| phase | folder | question |
|---|---|---|
| 0 | `phase0_dex3_platform/` | Does the walker still walk and recover once the Dex3 hands are attached? |
| 1 | `phase1_force_estimation/` | From joint and IMU signals alone, can we detect, locate, size and classify external forces, and how fast? Deterministic observer vs learned vs hybrid. |
| 2 | `phase2_support_recovery/` | INVALID (recovery framing: the policy learned to fall). Kept for the record. |
| 3 | `phase3_sustained_forces/` | INVALID (same reason). |
| C1 | `compliance_stage1/` | On open floor, does the robot move with a force like a commanded spring–damper (K = 0…300 N/m) without falling or moving erratically? |
| C2 | `compliance_stage2/` | With a wall or desk in the yield path, does it lean into the support softly with hands/forearms and settle? |
| C3/C4 | `compliance_stage3/` | With movable objects (box, caster chair) and a person behind them: leans only on what can carry the load and never pushes into the person. C4 does the same with the Phase 1 force estimate in place of the true force. |

Every phase has a `videos/` folder.

> **Correction (2026-12-05).** The compliance-trained walkers (C1, C2b, C3) do not walk. Every one pins all five limb stiffness scales at the 0.3 floor and stays roughly in place under a 0.4 m/s command (−0.14 to +0.13 m/s, checked in mjlab and in the CPU harness). So the gains reported below (fewer falls, fewer person hits) came from a soft robot standing roughly in place, not from compliant walking. The benchmark here did not detect this. The "offset error" metric mixes falling behind the task path with yielding to the push. See `results/6_safety_layer/s0/README.md`: from identical states the soft response is still the largest safety lever, but it has to be bounded in time.
