# 5. Safe whole-body control system (current stage)

**Goal.** A humanoid you can command to walk and to use its hands, and which reacts to forces safely:

- it senses what is pushing it and how (impulse, sustained, its own contact, slip);
- it absorbs small disturbances;
- it yields compliantly to sustained ones;
- when a force is too much, it braces with its hand, forearm or hip on something that can carry the load (a wall or desk, but not a light box or a caster chair);
- it never moves erratically, and never shoves objects into people;
- it returns to its task as fast as is safe.

The plan is in `docs/SAFE_CONTROL_SYSTEM.md`. Robot: G1 with Dex3 hands, in simulation.

| phase | folder | question |
|---|---|---|
| 0 | `phase0_dex3_platform/` | Does the walker still walk and recover once the Dex3 hands are attached? |
| 1 | `phase1_force_estimation/` | From joint and IMU signals alone, can we detect, locate, size and classify external forces, and how fast? Deterministic observer vs learned vs hybrid. |
| 2 | `phase2_support_recovery/` | Can the robot learn to brace on supports that can take the load, and avoid ones that cannot? |
| 3 | `phase3_sustained_forces/` | Under sustained forces: does it yield and stop compliantly, then brace when the force is too much? |

Every phase has a `videos/` folder.
