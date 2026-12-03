# Human-aware recovery for a Unitree G1
## Research objective and first experiment

Build an onboard supervisor that can interrupt an existing G1 task policy during a push or slip, choose a feasible recovery, execute it, and hand control back. The primary hypothesis is that predicting both direct and object-mediated contact with people reduces simulated bystander contacts at a comparable rate of task resumption. A stationary robot provides a debug fixture. Walking provides the actual test: the same push during single and double support can require different actions.

The first scientific deliverable is a set of paired rollouts. From the same disturbed walking state, does hand support allow recovery where a step fails? From a matched scene with movable furniture, does that support displace something into a person? Does moving only the person change the preferred action? Establish these effects before building a room library.

## Implementation milestones

| Milestone | Setup and work | Evidence required to advance |
|---|---|---|
| 1. Reproduce a walker | Pin a MuJoCo version, an articulated G1 model revision, a compatible walking checkpoint and its deployment configuration. Load the 29-DoF model with active arms, simple palm collision pads, and the intended actuator limits. Match joint order, sign, gains, action scaling, observation normalization and control decimation. Stand, then walk a straight route on bare floor. | Repeatable walking at several initial phases. Log commanded and achieved targets. Inspect foot contacts, palm clearance and torque saturation. Save a short replay and the exact configuration. |
| 2. Build an interruptible experiment | A single executor owns the joint command stream. Normal mode accepts queued targets. Recovery invalidates the queue, increments a command generation number, and rejects late task commands. On release the walker receives the current observation and starts a fresh command sequence. Save and restore simulator integration state, model parameters, controller hidden state, action history, queue, estimator, random generators and disturbance schedule. | Replaying an identical branch reproduces the trajectory within declared numerical tolerance. A delayed old command cannot overwrite recovery. Measure the transition into and out of recovery. |
| 3. Map baseline difficulty | On open floor, run no disturbance and finite-duration torso pushes. Vary direction, impulse, application point and gait phase. Add floor patches with reduced effective foot–ground friction for slips. Verify loaded-foot sliding in the logs. Include normal passages near objects. | A baseline chart by phase and severity identifies easy, recoverable and severe cases. Preserve all severity bands for evaluation. |
| 4. Learn a shared recovery controller | Alternate open-floor and reachable fixed-wall trials. Begin with standing or slow walking for debugging, then reset from actual disturbed walking states. A single PPO actor receives recent proprioception, previous action, a feet-only or brace command, and optional hand, contact point and normal. Output bounded joint targets tracked by the low-level servo. Vary side, wall distance, approach angle, speed and intervention delay. Add a fixed horizontal desk surface testing a different loading direction. | Matched rollouts show a repeatable region in which bracing supports load, arrests the fall, releases, and returns control to the walker. Feet-only succeeds in other states. Tapping the wall or hanging on it indefinitely fails. |
| 5. Introduce uncertain supports and people | Add a movable box, a wheeled chair with hidden brake state and a person proxy. Practice the shared controller on moving as well as fixed contact targets. Include missed contacts and supports that yield. Freeze the motor policy for candidate comparisons. Fork each sampled state into continue, feet-only, and plausible hand-contact actions. | Direct contacts and secondary collisions are distinguishable. Chair motion and conclusions survive reasonable friction, timestep and collision-geometry variation. At least two actions have different consequences across a meaningful subset of states. |
| 6. Train and evaluate the selector | Use scripted geometry rules first, then fit a small supervised predictor of outcomes per candidate from branched simulations. Include nominal gait, near misses and false alarms. Train with realistic intervention delays. Run the complete supervisor continuously, with no simulator push-onset flag. Add data from states the supervisor itself visits and retest on fresh scenarios. | With the same inputs, candidates and motor policy, measure improvement over the rule in held-out trials at matched task resumption. Quantify false interventions and late decisions. |
| 7. Replace privileged perception and test transfer | Run the same frozen benchmark with ideal scene estimates, degraded estimates, and estimates from rendered onboard RGB-D. Test local memory on/off and then a second nominal policy. Introduce held-out room layouts, props and moving proxies. | Report what degrades from contacts and control, from perception, from timing, and from changing the upstream policy. Use separate labels for privileged-state and sensor-based results. |

### Training decisions

Use simulator information for reward, rollout labels and optionally a privileged critic. The deployed actor can receive joint positions and velocities, IMU measurements, estimated contact or slip, observed surface patches, person tracks, previous action and active task constraints. Exclude true friction, brake bit, future human trajectory, perfect external wrench, and ground-truth disturbance onset. Validate every estimated signal against what the eventual robot can supply.

For PPO, reward arresting the disturbance and sustaining stability through handback. Shape exploration with approach to a commanded palm target and progress toward reducing excess angular velocity. Penalize high-impact ground contact, actuator saturation and abrupt targets. Test for reward exploits: leaning forever, tapping an object, locking the knees or walking off course. Evaluate goal completion with direct measurements independent of reward.

A controlled descent becomes a third motor command once trials identify states where stepping and bracing both fail. Define its terminal posture, protected body regions and post-impact stability. Getting up and restarting after a fall can be a later task. Keep descent, upright recovery and uncontrolled fall separate. Human fall video is optional if descent exploration stalls. First compare simple keyframes and simulation training under identical trial budgets.

## What is safe and what is a good contact?

A candidate is an action in context: continue, recover using the feet, or use a particular hand at a particular surface point. Use reach and surface orientation to prune impossible candidates. Retain multiple alternatives when plausible. Include adjacent people, objects that may move after contact, and the swept space of the robot in each score. Skip deliberate contact targets on people or designated fragile surfaces. Choice of a permitted target still requires checking the downstream effect.

Record direct robot–person contact and displaced-object–person contact as two primary outcomes. People of all sizes are protected; vary proxy height, seated posture, motion and visibility to identify worst-performing groups. Distinguish fragile-property damage proxies (knockover, drop, excess impulse) from person contact. A fragile object can sit on a usable table. The table itself need not be struck hard enough to tip for the contents to fall. Simulator impacts and distances are proxy measures and do not establish injury thresholds.

Select among candidates satisfying a calibrated estimated person-contact risk budget, then prefer stable recovery and task resumption subject to robot impact limits. Sweep the risk threshold and compare the resulting tradeoffs. When every option is risky, report that state and use a predefined least-risk fallback. Report the fraction of failures that no tested candidate avoided. Evaluate probability calibration, especially on held-out dynamics. A learned risk threshold offers an empirical operating point, not a safety guarantee.

## Scene generation and physical generalization

Start with a seeded Python generator producing MJCF from a small component catalog. Give each asset separate visual geometry, collision shapes, joint constraints, masses, inertias and friction parameters. Store hidden physics in the episode manifest, away from policy observations. Reject initial overlaps and impossible routes. Preserve cases where a support is just out of reach, a person is occluded or all options fail. Use matched variants that change one fact and keep all other random choices fixed.

| Scene | Objects | Contrast |
|---|---|---|
| Floor and wall | Ground, low-friction patch, fixed wall | Identical push with and without a reachable wall; slip during stance with a usable or slippery landing region. |
| Furniture test area | Wall, anchored desk, free box, four-legged chair, wheeled chair, person proxy | Equal-looking supports with different mobility; equal mobility with different appearance; same chair with a person inside or outside its travel path. |
| Classroom | Desks, loose chairs, seated or small person proxies | A reachable desk vs a chair that can slide into an occluded person. |
| Home | Counter, dining chair, floor patch | A reachable counter can help on a slip; a chair can slide or tip. |
| Lab | Bench, wheeled cart, fragile item on a surface | Direct bracing can be acceptable while shifting the supporting surface drops an item. |
| Factory | Fixed workstation, cart, moving worker proxy | A person enters the cart's future path after the initial support ranking. |

Before rollout generation, test each support in isolation with known loads: displacement, rolling distance, onset of tipping and settling. Give the chair explicit passive wheels or validate a reduced mobility model against a wheeled reference. Locking wheels must still allow tipping or skidding when appropriate. Use visually similar variants across physics conditions. Hold out entire asset families (e.g., train on chairs, test on carts), scenarios and room layouts.

Apple HALO uses synthetic Infinigen rooms. RoboCasa offers kitchen environments. Holodeck reports classroom, laboratory, and warehouse categories; MolmoSpaces provides a MuJoCo route for diverse scenes. Use these for a limited set of visual transfer trials after checking scale, collisions, wheel joints and grounding. Verify individual imported assets and their reuse terms. A photorealistic static mesh of a chair can silently turn a mobile hazard into a perfect brace. A World Labs-style scene generator is optional for appearance diversity. Build the manipulation-relevant physics explicitly.

## Sensor interface and local memory

Use simulated encoders and IMU for the fast loop. Mount an RGB-D camera at the intended head location with the actual field of view, intrinsics, extrinsics, timestamp behavior and update rate once a target G1 is identified. Depth yields surface geometry; RGB or another detector supplies person and fragile-object semantics. For early experiments, use simulator masks and depth as an oracle, then replace masks with a detector. Keep those results separate. Depth alone cannot certify load-bearing capacity or observe a hidden wheel lock.

Back-project depth, transform measurements at capture time into a local odometry frame, and track nearby surfaces and people. Keep contact patches with center, extent, normal, recent velocity, timestamp, uncertainty, and semantic confidence. Track unseen people for a bounded interval while expanding their possible location; stale space becomes unknown. Preserve a coarse unknown/occupied mask for obstacles that tracking misses. At each control tick transform relevant tracks into the body frame. Bound the radius by the reachable regions of the robot, displaced supports and moving people over the recovery horizon plus sensing delay. Start with a small fixed cap, measure boundary misses and increase it until the effect is understood. Vary radius, track count, memory age and odometry error; measure latency, memory and contacts. Avoid discarding someone because they just left the camera image or lie outside arm's reach.

Run perception asynchronously. The executor reads the latest timestamped estimates without blocking. A 50 Hz selector and roughly 30 Hz depth are provisional design points; use the expected hardware specifications and measure achieved rates. Record image age, disturbance detection, command cancellation, first applied recovery command and first effective change in motion. Sweep imposed delay to establish the latest successful intervention. A stale observation can invalidate a brace even if neural inference is fast.

## Evaluation, compute and hardware progression

Compare (1) nominal walker, (2) feet-only recovery, (3) fixed-support/geometry rule, (4) learned candidate scorer with identical skills, (5) best available action per branch with hindsight. If resources permit, add a single scene-conditioned end-to-end PPO policy with comparable observations and budget. Score event detection separately by comparing ideal vs observed activation. Compare person-aware scoring vs a balance-only score, and perception with vs without local memory. Hindsight is a diagnostic upper bound within the tested candidates.

Report episodes with any person contact and with each contact type, upright recovery, controlled descent, falls, fragile-item displacement, peak/accumulated impact proxies, return to route, task success, unnecessary interventions and timing. Track consequences beyond handback until the robot and furniture settle or a declared timeout expires. Classify timeouts explicitly. Report both clean-walking cost and recovery-trial benefit. Pair methods on the same scenes, use multiple training seeds, and compute paired uncertainty intervals resampling independent scenarios. Keep sibling branches in one split. Report results on both a deliberately balanced challenge set and the stated sampling distribution; neither establishes field accident frequency.

On Engaging, use versioned code/configuration, short headless CPU rollouts and Slurm job arrays for independent scenarios. Record rollout steps per second, CPU-hours, peak RAM, checkpoint size and replay reproducibility. Benchmark one PPO job before reserving larger allocations. Use GPU acceleration where measured throughput warrants it; verify identical contacts on a replay subset if switching backend. Generate tabular outcomes broadly and render selected rollouts plus camera-model training data. Increase independent states in batches and plot held-out performance against dataset size. Stop scaling if the physics, motor controller, or sensors limit performance.

Hardware is a later validation stage conditional on access to an appropriate G1 and a qualified test facility. Match the exact model, servo interface, hand surface, payload, camera calibration and compute budget. Use recorded onboard observations and shadow-mode decisions first. Bench-test cancellation and watchdog behavior, then use a supervised tethered setup, fixed padded support, instrumented test objects and person surrogates. Keep a separate emergency stop and independent operator. Quantify tether effects. Progress from stationary small disturbances to walking only after transfer criteria are met. Log applied commands, actual latency and contact outcomes. Without hardware, report a simulation study with sensor and dynamics sensitivity tests.

## First four work sessions

1. Reproduce a public compatible G1 walker; record one stand/walk replay and a configuration manifest.
2. Implement the seeded push harness and branch restore. Verify ordinary walk, no-op intervention and stale command rejection.
3. Generate a small bank of gait-phase and impulse sweeps. Plot baseline recovery; add one wall and verify intentional palm loading with a debug controller.
4. Launch a paired training pilot for feet-only and fixed-wall recovery. Use its measured throughput and failures to budget the next run. Defer full-room acquisition until a contact choice changes a measured outcome.

## Reference implementations and scene sources

- [Unitree RL Lab, including G1-29DoF deployment](https://github.com/unitreerobotics/unitree_rl_lab)
- [Unitree G1 model variants](https://github.com/unitreerobotics/unitree_rl_gym/tree/main/resources/robots/g1_description)
- [MuJoCo simulation and integration state](https://mujoco.readthedocs.io/en/stable/programming/simulation.html)
- [Apple HALO data pipeline](https://github.com/apple-aiml-research/ml-halo/blob/main/datagen/docs/data_pipeline.md)
- [RoboCasa environments](https://robocasa.ai/docs/introduction/overview.html)
- [Holodeck scene types](https://openaccess.thecvf.com/content/CVPR2024/papers/Yang_Holodeck_Language_Guided_Generation_of_3D_Embodied_AI_Environments_CVPR_2024_paper.pdf)
- [MolmoSpaces](https://github.com/allenai/molmospaces)
- [MIT Engaging](https://orcd.mit.edu/resources/about-engaging-cluster)

This is a proposed experimental design. No simulation, throughput benchmark or hardware trial has been run for this plan.
