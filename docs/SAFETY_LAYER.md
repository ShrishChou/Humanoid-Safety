# A policy-agnostic safety layer for humanoids: assessment and plan

Status: proposal, 2026-12-05. It reframes the compliance work (`COMPLIANCE_PLAN.md`) as one part of a larger goal.

## 1. The goal, stated precisely

Deploy robots that run *any* task policy (a learned walker, a teleoperation stream, a VLA) on top of a **base safety layer**. The layer takes the policy's commands and the robot's state and surroundings, and turns them into motion that is safe, in this order:

1. **People.** Bounded force, pressure and energy at any contact with a person. No arm swinging through the space around a person.
2. **The robot.** No uncontrolled falls. When balance is lost, a controlled descent to a stable posture, or a brace on something that can carry the load.
3. **The task.** Interfere as little as possible; resume when it is safe.

The layer must work whatever policy runs on top. It should port to another body by changing a model description and retraining a small part, not by redesigning it.

## 2. Where we are, honestly

**How the compliance is learned now (C1–C3):**

- A virtual mass–spring–damper with a chosen stiffness K is driven by the true external force. Integrating it gives a target "give" path `x_ref(t)`: how far the body should yield.
- The walker is commanded `v_task + ẋ_ref`. RL rewards, in order:
  - no damage and no falls;
  - the actual displacement matching `x_ref`;
  - smoothness;
  - in stages 2–3, low contact force, objects not moved, and no force on the person.

**What it showed** (plain walker → trained policy, single-seed benchmarks):

- Falls: 32% → 8% (C1).
- Person hit with more than 140 N in stage 3: 25% → 11% of scenarios (C3).
- Damage events in stage 3: 5% → 1%.

**What it does not do:**

1. **It is kinematic yielding, not physical compliance.** Only *where the pelvis goes* is compliant. Every joint is still a stiff PD loop, so an arm that hits a person is driven as hard as before. For people, link-level impedance and energy are what matter, and this does not touch them.
2. **It got jerkier.** Joint-target change rose from about 0.28–0.30 to 0.36–0.37 in every stage. That fails the "no erratic motion" requirement.
3. **The object scenarios are artificial.**
   - The wall, desk, box or chair is teleported in at the moment of the push, beside a robot that keeps walking forward. So the robot often walks past it.
   - It has never learned to use an object that was already there, chosen from several, in an arbitrary direction.
   - The furnished scenes in `results/3_furnished_scenes` (house, factory, school, sidewalk, with people) already avoid this.
4. **It is one end-to-end policy.** Safety and task are trained into the same network, so it cannot sit underneath a different task policy. It is not a base layer.
5. **Falls are treated as failures to avoid, not as events to manage.** There is no learned "how to go down safely" behavior.

**What transfers directly:**

- **The Phase 1 force estimation** (momentum observer v2 plus the learned classifier). It is model-based and works on any rigid-body robot with a URDF.
- **The evaluation harness**, with metrics in safety order.
- **The earlier supervisor result.** Command-level steering cuts contact force 3–10× but avoids contact in only 16–35% of conflict states (`ROADMAP.md`). So a safety layer must reach *below* the command interface.

## 3. Where humanoids are most limited for safe deployment

Ranked by how much each blocks deployment:

1. **No passive safe state.**
   - A wheeled base or an arm stops and stays put; that is its safe state, and safety standards are built on it (stop categories, speed and separation monitoring, power and force limiting in ISO 10218 / ISO/TS 15066).
   - A humanoid collapses when power is cut. Its safe state (crouch, kneel, sit, brace) has to be *actively reached*, by the same controller that may be failing.
   - Standards work for robots that need active control to stay stable (ISO 25785-1, in development) exists because of this.
   - **This is the central gap.**
2. **Falls are the dominant hazard.**
   - Rough potential energy at the CoM: G1 about 35 kg × 9.81 × 0.7 m ≈ 240 J; a 70 kg full-size humanoid about 700 J.
   - Arms and head move at the height of a person's head and chest.
   - Recovery reflexes (wide arm swings, fast steps) are themselves a hazard to anyone nearby.
3. **No whole-body contact sensing.** Joint encoders and an IMU, sometimes wrist F/T, no skin. Contact on the arms or torso must be *estimated*. Our observer detects it at 35 N in about 40 ms on the torso and about 200 ms on the hands. That is useful, but slow for a fast arm strike.
4. **No verifiable layer between a learned policy and the motors.**
   - Cobots meet the standards with simple, certifiable limits on speed, force and power.
   - Learned humanoid controllers are black boxes that act directly on PD targets.
   - Nothing bounds what they can do near a person when they go out of distribution.
5. **Limited knowledge of the surroundings at the reflex time scale.** Where people are, and what can carry load (wall yes, box no), must come from perception with latency and errors.

Notes on walkers and form factors:

- Force-adaptive walkers such as FALCON (our G1-Force-Movement port) are robust but imprecise in position. In a layered design that is acceptable: precision is the task policy's job, and the walker can be swapped.
- Wheeled bases avoid hazards 1–2 entirely, which is why they deploy first. They pay for it in stairs, clutter and reach.

## 4. Proposed architecture: a shield under any policy

The established pattern is **Simplex** (a high-performance controller, a verified fallback, and a switch) and **safety filters** (minimally modify the commanded action to keep the state inside a safe set; for example control barrier functions or reachability-based filters).

Adapted to a humanoid, by time scale:

| layer | rate | does what | model-based or learned |
|---|---|---|---|
| **L0 limits** | every control step | Joint position / velocity / acceleration / jerk limits. Per-link speed and kinetic-energy caps that tighten with distance to a person (speed and separation, plus power and force limiting à la ISO/TS 15066). Self-collision. A QP that minimally changes the policy's joint targets. | model (URDF, actuator limits): **transfers across bodies** |
| **L1 contact reflex** | 50–500 Hz | Observer detects contact, locates it and sizes it. The contacted link switches to low impedance (admittance) and yields, capping the force. The C1–C3 yielding becomes this one mode. | observer: model; classifier: learned per body |
| **L2 risk monitor** | 50 Hz | Is a fall coming, and how soon? Capture-point / capturability margin, learned fall probability (Phase 1 `head_fall`), sustained-force estimate. Must be calibrated: lead time vs false alarms. | hybrid |
| **L3 fallback** | when L2 fires | **Safe-descent / brace policy**: from the current state, reach a statically stable posture (crouch, kneel, sit, hand on a load-bearing surface). Minimize impact force, jerk, and link energy near people. Arms stay close unless bracing. Uses objects only if they can carry the load. | learned, per body (or conditioned on body parameters) |
| **Supervisor** | 10 Hz | Stop category, when to hand back to the task policy, logging. Command-level steering (the existing learned supervisor) lives here as mitigation. | hybrid |

**Why layers and not one policy:**

- L0 and L1 can be verified and certified.
- The task policy can be swapped.
- Failures can be attributed to a layer.

**The cost:** the filter can fight the task policy (chattering, or pushing it out of distribution). Two mitigations: let the task policy observe the intervention, or fine-tune it with the filter in the loop.

## 5. Across embodiments

| | arm / wheeled base | quadruped | humanoid |
|---|---|---|---|
| **safe state** | stop | sit or lie down; low CoM, wide support | must be reached actively |
| **power loss** | stays put | collapses from about 0.3–0.5 m | falls from a CoM at 0.7–1.0 m, head at 1.3–1.8 m |
| **main hazard to people** | arm contact, base collision | leg strikes, collision | falls onto people, arm swing at head/chest height, stepping on feet |
| **contact sensing** | wrist F/T, bumpers, often joint torque | estimated | estimated, sometimes wrist F/T |
| **L0 / L1** | standard (cobots) | same method, new URDF | same method, new URDF |
| **L2 / L3** | trivial | small: sit-down policy | the hard part: descent and brace policy, fall prediction |

**What transfers without retraining:** the L0 constraints and the L1 observer, generated from the robot model (mass, inertia, kinematics, actuator limits). Also the metrics and the scenario suite.

**What does not:** the fall predictor, the fallback policy, and the brace geometry (hand shape, arm reach). Two options for these:

- train per body;
- train one policy across randomized bodies (mass, link lengths, actuator limits), conditioned on a body descriptor, as in cross-embodiment locomotion work (e.g. URMA, "One Policy to Run Them All").

Test this on a second humanoid (Unitree H1, Booster T1 or Apptronik Apollo from MuJoCo Menagerie) and on a quadruped (Go2) as a control. The local Menagerie checkout has only the G1, so these need a fetch.

## 6. What we need to do

Each step has metrics and videos, failures included.

| step | what | pass criterion |
|---|---|---|
| **S0 scenarios and spec** | Objects and people exist from t = 0, in the furnished scenes. The task policy walks routes and reaches. Hazards arrive in any direction at random times: pushes, trips/slips, actuator dropout or torque loss, a misbehaving task policy (noisy or adversarial actions). Metrics: peak force and pressure on people against ISO/TS 15066 body-region limits (140 N quasi-static / 280 N transient for the chest); link speed and energy inside a person's zone; joint jerk; fall impact (peak head/torso acceleration and impact force); time to safe state; task completion. | Baselines for the plain walker, C3 and the existing supervisor on the new suite. |
| **S1 L0 filter** | QP filter on the walker's joint targets: limits, plus speed and energy caps near people. No learning. | Person-zone link energy and jerk bounded by construction; task completion cost measured. |
| **S2 L1 reflex** | Observer-triggered link admittance. Then decide whether the learned C3 yielding adds anything on top. | Peak person force down at matched task completion. |
| **S3 L2 monitor** | Calibrate fall prediction: lead time vs false alarms per minute, across hazards. | ≥ 300 ms lead time at ≤ 0.1 false alarms per minute (target, to be checked). |
| **S4 L3 fallback** | Train the safe-descent / brace policy from states produced by many policies and hazards. Reward outcomes (impact, damage, person force, jerk, reaching a static posture), not reference tracking. Objects come in as a list (pose, height, capacity), as perception would give them. | Falls end in a static posture with peak impact and arm energy near people below the plain walker's by a set margin. |
| **S5 policy-agnostic test** | Swap task policies: our walker, the stock mjlab velocity policy, a noisy or adversarial policy. | Safety metrics hold within a tolerance across policies. |
| **S6 second body** | H1 or T1 (and Go2). L0/L1 from the URDF only; L2/L3 retrained or conditioned. | Same as S5. |

**What happens to the current work:**

- C1–C3 stay as evidence that a learned walker can follow a commanded yield. That yielding becomes the L1 mode.
- C4 (estimated force) is on hold until S0 exists; running it on the teleported-object scenarios would not tell us much.
- The phase 2–3 "use objects" goal becomes part of L3: bracing on a load-bearing object is one way to reach a safe state.

## 7. Decisions needed and risks

- **Fallback posture set.** Which postures count as "safe" for the G1 (crouch, kneel, sit, hand-brace), and whether the robot must be able to get up again unaided.
- **Person model.** A capsule proxy now. Is body-region-resolved contact (head vs chest vs arm) needed to use the ISO/TS 15066 limits properly?
- **Contact detection latency.** About 200 ms on the hands is slow for arm strikes. L0 (energy caps near people) has to carry that case, not L1.
- **Sim-to-real.** Everything so far is simulation. L0 and L1 are the parts most likely to transfer as is.

## 8. Status after S0 / S1 (2026-12-05)

Results are in `results/6_safety_layer/s0/README.md`. There were 1024 identical-state comparisons, and a 10 ms replicate agreed on 92.6% of state classes.

- **Person contact.**
  - 26% of person states had a harmful contact (> 140 N) that some tested action avoided; 2.3% were unavoidable within the tested set; 6% could be avoided only by falling.
  - The contact comes from the legs (person beside the path) and from shoved objects (person behind a box or chair), mostly while the robot is still upright.
- **L0 as designed (S1) hindered recovery.**
  - The arm rate limit and the arm approach-speed cap each raised falls significantly (24% → 32% together) and did not reduce harm.
  - Letting the policy observe the filtered action made harm worse.
  - So L0 limits must not take balance authority during a recovery, and must not feed their edits back into an untrained policy.
- **Command-level supervision has a low ceiling.** The best command in hindsight leaves 21% harm (vs 35%); the deployed supervisor found 3% of the avoidable cases.
- **Soft whole-body absorption (C3) is the large lever.** Person hits 35% → 8%, falls 24% → 14%, damage 11% → 3%. But C1–C3 pin stiffness at the floor and do not walk.

**Decision:** the first new skill is a gated compliant-absorb reflex (L1). It is triggered by the Phase 1 detector, learns per-limb impedance, is bounded in time, and hands back to the task walker. Its pass criteria on S0 are in the S0 README. Safe descent (L3) comes second.

## 9. First capability: yield and resume (2026-12-05)

Results are in `results/6_safety_layer/yield_resume/README.md`: S0's walking states, branch parameters chosen on half the gait phases and reported on the other half.

- **Shoves: works.** A brief stop, triggered by the momentum observer at 35 N (median latency about 40 ms; zero false alarms in 20 minutes of walking), passes more often: 76% → 84%, p = 0.03. It cuts harmful person contact from 41% to 25% (p = 0.006), with falls at 1% vs 0%, and the robot resumes walking (94%).
- **Sustained pushes: stopping is the wrong response.** Pass falls from 34% to 23%. The observer's time above threshold does not separate shoves from pushes reliably.
- **Lowering an untrained walker's stiffness makes it fall,** even at 70% gain. Compliance has to be trained into the policy, and C1–C3 show that training it in without a task-retention term loses walking.

**Next:**
1. a shove/push classifier from the observer (force profile, not just duration) or Phase 1's learned type head;
2. a learned response for sustained pushes (walk with the push, or brace), trained from S0-style branch states with a resume requirement;
3. safe descent for the 120 N cases.
