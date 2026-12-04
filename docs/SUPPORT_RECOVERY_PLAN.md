# Plan: compliant recovery that uses nearby objects for support

Status: plan, 2026-12-04. It follows from the E1–E2, A/B, S1–S2 and J1 results in `ROADMAP.md`.

## The goal, stated as something we can test

When the G1 is pushed while walking, it should do two things:

- **Absorb the disturbance compliantly.** No flailing, no leg flings, and peak impact and joint loads stay low.
- **Use a nearby support when that is the safest option.** That means a hand on a wall or table edge, or a controlled lean or descent against it.

It must not rely on supports that cannot take the load, such as a light box, a chair on casters, or a cart, and it must not push those into people.

The deployed robot knows the surrounding objects from lidar or a world model. In simulation we give the policy the same kind of information, with realistic noise.

## What our own results already settle

| finding | evidence | consequence |
|---|---|---|
| Filtering or clipping a trained walker's output does not make it calmer. | J1: rate limit 5 rad/s gives 47/48 falls; EMA 0.4 raises peak pelvis spin from 2.1 to 3.8 rad/s. | Compliance has to be trained, not imposed. |
| Making the whole walker smoother costs normal walking. | calm-r: 0.56 → 0.24 m/s; person-aware A (5×) learned to walk at about 0.25 m/s. | Do not keep reshaping the nominal walker. Put the new behaviour in a separate recovery policy that only acts after a disturbance. |
| A milder smoothness fine-tune is nearly free. | calm-r3: 0.45 m/s, recovery joint rate p99 15.8 → 12.2 rad/s, 0.24 vs 0.19 falls at 40 N·s, supported hallway recoveries 57 → 75/168. | calm-r3 is the best starting point for the recovery policy's weights. |
| Supports already help by accident. | 57/168 hallway pushes end with the original walker resting on furniture and upright; S2 falls are mostly at the curb or against walls. | There is real benefit to capture. But the walker never chooses a support, and it shoves light objects into people (S2: stroller, café chairs). |
| Choosing among walker commands cannot avoid contact; it only softens it. | E2 and S1: the oracle avoids 6–7 of 17–43 conflicts. | Environment-aware recovery needs new motor behaviour: hand contact and controlled lean or descent. Command selection alone is not enough. |

## Literature, and what each paper means for us

| work | what it does | relevance and gaps |
|---|---|---|
| [RecoverFormer](https://arxiv.org/abs/2604.22911) (2026) | Learned G1 recovery in MuJoCo. It chooses among stepping, hand bracing and CoM reshaping. The observation includes distances from each hand to 8 candidate contact regions. The reward gives +1 when a hand contacts a surface whose normal opposes the fall, and penalises harmful (wrist-over-torso) impacts. Pushes 50–200 N. Walls randomised 0.3–1.0 m. | Closest to our goal. Simulation only, no baselines, and the reward description is internally inconsistent. It treats every surface as rigid. It has no notion of a support that moves, and it does not consider people. |
| [Bracing for Impact](https://arxiv.org/abs/2505.11495) (Ames lab, 2025) | Model-based single-rigid-body MPC with HLIP stepping. The arms brace on a wall whose distance comes from lidar. It handles 70.6% of 1440 push cases versus 16.8% for stepping only. | Shows the gain from a wall, and that lidar wall distance is a sufficient input. Simulation only. Rigid wall, a single surface, and hand force planned rather than learned. |
| [Wang & Hauser, hand-contact fall stabilisation](http://motion.cs.illinois.edu/papers/ICRA2018-Wang-HandContact.pdf) (2017–18) | Optimal-control hand contact with rails and walls during falls. | Classic baseline for contact selection. Too slow and model-dependent to be our deployment method. |
| [SafeFall](https://arxiv.org/abs/2511.18509) (2025) | A GRU fall predictor gates a protective RL policy on a real G1. Impact reward weighted by body vulnerability (1000 / 1 / 0.5). Peak contact forces −68.3%, joint torques −78.4%. | The architecture we want: a gated recovery policy plus vulnerability-weighted impact costs. No environment use, flat ground only, about 280 GPU-h. |
| [FIRM](https://arxiv.org/abs/2511.07407) (2025) | Fall-safety policy from demonstrations plus RL. Uses impact terms (momentum change, body yank). Real G1. | Impact-shaping reward terms worth copying. No perception of the environment. |
| [Self-protective falling](https://arxiv.org/abs/2512.01336) (2025) | RL discovers an arm "triangle" brace on the floor. | Emergent bracing appears once impacts are penalised and the robot is allowed to fall. |
| [Variable stiffness RL](https://arxiv.org/abs/2502.09436) (2025, quadruped) | The policy outputs stiffness per leg or joint. Per-leg stiffness 85.7% vs fixed 81.8% success under pushes up to 300 N. | Learned compliance helps most for large pushes. A per-limb scalar is enough and stays deployable. |
| [FACET](https://arxiv.org/abs/2505.06883) (2025) | The policy tracks a commanded impedance (virtual spring–damper on the CoM). 80% lower collision impulse. | An alternative way to get compliance, by command rather than output. Useful for the "sustained force" level later. |
| [FALCON](https://arxiv.org/abs/2505.06776) (2025) | Adapts to 0–100 N sustained end-effector forces with a torque-limit-aware force curriculum. Our G1-Force-Movement repo is its port. | The "sustained force" half of the user's second level. Not about impacts or supports. |
| [PROBE](https://arxiv.org/abs/2505.11848) (2025) | A quadruped infers obstacle size and whether it is movable from proprioception history. | Mobility can be estimated from contact as well as perception, which helps once a hand touches the support. |

**The gap.** No published work combines three things:

1. learned environment bracing on a humanoid;
2. awareness of how much load each support can take (wall vs. table vs. box vs. caster chair);
3. safety of the people near the support.

Every bracing paper assumes rigid surfaces, and no learned bracing result has run on hardware. That combination is the contribution.

## Recommended design

**1. Architecture: a gated recovery policy, not a new walker.**

- The nominal walker keeps running the task. A disturbance detector hands control to a separate recovery policy. The harness already has `Mode.RECOVERY` and an Executor with handover.
- The recovery policy is initialised from calm-r3. New inputs start with zero weights, so it begins as the walker.
- It hands control back once the robot is stable, supported, or has finished a controlled descent.
- This is SafeFall's structure, and it avoids the slow-walking exploits we hit twice.
- The detector starts as an oracle (push onset), then becomes a learned predictor with about 100 ms latency, the value the S1 supervisor was already built for.

**2. Information about objects: an object list with physical support capacity.**

For each of the K = 4 nearest candidate surfaces, the policy gets:

- the closest point relative to the pelvis, in the yaw frame (3);
- the surface normal (3);
- the height of the top edge (1), because a table edge is graspable and a wall is not;
- the extent along the surface (1);
- **support capacity**: the horizontal force the support resists at hand height before it slides or tips, min(μ·m·g, m·g·d / h). This is clipped to 1000 N, so a wall or anchored object reads 1000 N;
- a "rolls" flag, for casters;
- a valid mask.

Why this choice:

- **Capacity is the quantity that matters physically.** A 30 kg table resists about 120 N before sliding; a 3 kg box about 12 N. Capacity says that directly, where a class label would force the policy to infer it.
- **It is computable at deployment.** Lidar or the world model gives geometry and a semantic class. The class gives priors on mass and friction (`hsafe.scene_assets` already holds sourced values), and the capacity follows from them. It can later be refined online from contact, PROBE-style.
- **It matches how the scenes were built.** Our scene metadata already contains everything needed to compute it.
- **Not a height map first.** A height map carries no mobility information, and it is heavier to learn. Add one later, if clutter shapes matter.

Training noise:

- position noise of 5–10 cm;
- missing objects (10% dropout);
- capacity error of ±50%. If it is mis-estimated, the policy must fall back on what it feels on contact.

**3. Compliance: learned per-limb stiffness plus impact costs.**

- The action is joint targets plus 5 stiffness scales (left arm, right arm, left leg, right leg, waist), each in [0.3, 1.5] × the trained gains, with damping tied to stiffness.
- The real G1 low-level controller accepts kp and kd per command, so this is deployable.
- An arm that is stiff when supporting and soft when cushioning is exactly the behaviour wanted. The quadruped paper found per-limb stiffness as good as per-joint, with 5 dimensions instead of 29.
- Ablation: fixed gains.

**4. Reward: a controlled hold, not survival at any cost.**

| term | form | purpose |
|---|---|---|
| stable | decay of pelvis linear and angular velocity after the push, with a bonus when the robot is supported and quiet for 0.5 s | "controlled hold" |
| useful support | + when a hand contacts a surface whose normal opposes the fall and the load stays under that support's capacity | use walls and table edges |
| overload | − (hand force − capacity)⁺ and − object displacement or velocity | do not lean on boxes or caster chairs |
| impact | SafeFall-style vulnerability-weighted peak contact force on robot bodies (head ≫ torso > limbs), plus momentum-change and yank terms from FIRM | absorb softly |
| smoothness | action rate, joint acceleration and torque peaks, at calm-r3 levels (×3) | no erratic motion |
| people | − contact force on a person, − an object pushed into a person | safety |
| fall | moderate termination penalty, only for head or torso hits and uncontrolled ground contact; a controlled seated or knee descent is not terminated | stops "survive at all costs" from dominating |

Risk: the policy may learn to always lean or sit down. Counter-measures:

- a reward for handing back to the walker upright;
- a penalty for time spent in recovery;
- open-floor episodes where support is never optimal.

**5. Training environment: primitives with physics randomised.**

- Use mjlab on GPU, with walls (fixed), table-like objects (a top on legs, a single free body), boxes and caster chairs, all built from primitives for speed.
- Per environment, randomise mass (2–200 kg; walls fixed), friction (0.3–0.9), caster vs. legs, geometry, distance (0.3–1.2 m) and side relative to the push.
- People are sometimes behind or beside the movable objects.
- Pushes during walking: 10–40 N·s in any direction, biased toward objects.
- Level 2 adds sustained forces: FALCON-style ramp-hold-ramp at 20–80 N.
- Curriculum: open floor → one wall → table edge → movable objects → clutter with people.
- The rich mesh scenes (S2, 36 variants) stay held out for evaluation only. That tests transfer from primitive training scenes to realistic furniture.

**6. Evaluation (exit gates).**

The new benchmark, S3, is a controlled support test: a wall, table, box or caster chair at 0.4–1.0 m, a push toward it or away from it, with and without a person behind it.

Metrics:

- falls;
- vulnerability-weighted peak impact;
- supported recoveries;
- object displacement;
- person contact;
- jerk (J1 metrics);
- walking speed after handover.

Comparisons:

1. torso-load walker;
2. calm-r3;
3. recovery policy without object inputs;
4. recovery policy with geometry but no capacity;
5. full design;
6. full design with fixed gains.

Gate 1 passes if (5) beats (1) and (2) on falls plus impact when pushes go toward fixed supports, and also loads light objects less than (4) does. That last part is the "wall but not box" test. Then S2 is re-run with the recovery policy and the S1 supervisor together.

## Steps and rough compute

| step | work | exit criterion | compute |
|---|---|---|---|
| 1 | mjlab support-recovery environment: primitive objects with randomised physics, the object-list observation with capacity, gated episodes (walk → push → recovery takes over), and the reward above. Mirror the same objects and capacity computation in the CPU harness and in S3. | The passive torso-load walker in the new environment reproduces S2-like statistics; observations and capacity in mjlab and the harness match. | CPU / dev |
| 2 | Train the recovery policy from calm-r3 weights, oracle trigger. Ablations (3), (4), (6). | Gate 1 | about 4–6 runs × 1–2 GPU-h |
| 3 | Learned trigger (100 ms) and handover back to the walker; evaluate on S2 (held-out scenes) with the S1 supervisor. | No regression in no-push runs; fewer falls (curb and walls) and less object-mediated contact than S2 today. | CPU |
| 4 | Level 2: sustained plus impulsive forces (leaning loads, a person pushing). | Holds under 20–80 N sustained loads without walking-speed collapse. | GPU |
| 5 | Perception realism: noisy object lists, missing objects, capacity from class priors; a plan for lidar segmentation → object list on the real G1. | Graceful degradation curves. | GPU |

Videos of failures and matched comparisons for every evaluation, as before.

## Open decisions for the PI

- **Whether controlled falls count as success.** Is a controlled sit or kneel against a wall an acceptable outcome, or must the robot end upright? This changes the termination and reward.
- **The fall-detector budget.** Is 100 ms realistic for the G1 IMU-based detector?
- **The hand model.** The G1 has either rubber mitts or a Dex3 hand. This determines whether "grasp a table edge" is in scope or only flat-palm bracing.
