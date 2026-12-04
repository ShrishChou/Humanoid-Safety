# A safe whole-body control system for humanoids (simulation first)

Status: plan, 2026-12-04. Robot: Unitree G1 with Dex3 hands, in simulation only for now. This plan supersedes the ordering in `SUPPORT_RECOVERY_PLAN.md`; that document's design choices (support capacity, per-limb stiffness, controlled-hold reward) are kept and placed inside the larger system here.

## The system we want

A humanoid you can command to walk somewhere and to do something with its hands (reach, carry, pull, with hand force under control). While it does that, it should:

1. **Feel what is acting on it** within about 50–100 ms: a push, a sustained load, its own contact with an object, or a slip.
2. **Respond in proportion:**
   - small disturbances are absorbed with no visible reaction;
   - a sustained moderate force (a person guiding it, a leaning load) makes it **yield compliantly** and stop instead of fighting;
   - a large disturbance makes it **brace on whatever can carry the load** (a wall, a desk edge) with the hand, forearm or hip, chosen by position and load capacity;
   - an unrecoverable one leads to a **controlled descent** against a support.
3. **Return to the task as quickly as is safe.** Time-to-resume is the main measure.
4. **Never move erratically, and never push objects into people.**

## The five layers

| layer | job | inputs | status |
|---|---|---|---|
| L0 Walker | walk at the commanded velocity, place hands where commanded, apply hand force (FALCON port) | proprioception, velocity and hand commands | have: reach, torso-load, calm-r3; hand-force stage in G1-Force-Movement |
| L1 Disturbance observer | estimate the external wrench and where it acts (torso, pelvis, left or right hand), classify it (impulse, sustained, own environment contact, slip), and predict a fall (time-to-fall) | 0.1–0.3 s of proprioception history and commanded torques | **new; Phase 1** |
| L2 World model | the K nearest support candidates: geometry plus **support capacity** (horizontal force the object resists at contact height), a rolls flag, and nearby people | lidar or a world model (in simulation: ground truth plus noise) | partly there (scene metadata, catalog masses) |
| L3 Response policy | one recovery network that is gated in on demand; absorb, yield, brace or descend emerge from conditioning on L1 and L2; per-limb stiffness output | proprioception, L1 estimate, L2 object list, Dex3 hand-shape action | **new; Phase 2–3** |
| L4 Supervisor | person-aware arbitration between task commands and recovery; handover | L1, L2, task | S1 exists (command-level) |

## Can joint information tell us an external force is acting? Yes. What is proven, and what is not

**Proven:**

- **Model-based detection works.** The generalized-momentum disturbance observer is the standard way to detect collisions and estimate external forces from proprioception. It needs no acceleration measurement, and its residual stays near zero in free motion ([Haddadin, De Luca, Albu-Schäffer survey](https://iris.uniroma1.it/bitstream/11573/1071580/5/Haddadin_Postprint_Robot-Collisions_2017.pdf); [Galbally & Jorda](https://arxiv.org/abs/1802.00546)).
- **It extends to humanoids, with torque sensing.** It handles detection, isolation (where on the body) and identification of contact forces, but used joint torque sensing ([Vorndamme, Schappler, Haddadin 2017](https://portal.fis.tum.de/en/publications/collision-detection-isolation-and-identification-for-humanoids/)).
- **Legged robots without force sensors:**
  - momentum-based Kalman filters ([sensorless quadruped wrench estimation](https://mail.scholarbro.com/p/240531-proprioceptive-estimation-of-external-wrenches-for-legged-robots-using));
  - disturbance observers combined in a factor graph ([KAIST](https://pure.kaist.ac.kr/en/publications/external-force-estimation-of-legged-robots-via-a-factor-graph-fra/));
  - learned contact estimators on the Mini Cheetah ([Lin et al.](https://arxiv.org/abs/2106.15713)).
- **On the G1 specifically**, a whole-body disturbance observer without force or torque sensors improved robustness under pushes and payloads ([ADAPT, 2026](https://arxiv.org/abs/2606.16542)).
- **Our own result.** The G1-Force-Movement hand-force MLP (proprioception only) reached magnitude R² 0.94 with separate trunks, though direction cosine was only about 0.45 (`G1-Force-Movement/docs/RESULTS.md`).
- **Fall prediction from proprioception** is established ([AAAI 2010](https://www.cs.huji.ac.il/~jeff/aaai10/02/AAAI10-319.pdf); SafeFall's GRU predictor takes under 0.5 ms).

**Not established:**

- **Classifying the disturbance type on a walking humanoid**, quickly enough to choose a response. Is it an impulse, a sustained force, the robot's own contact with an object, or a slip? The closest result classifies a brief push vs a sustained force vs an obstacle from the temporal shape of a forward-model prediction error with at least 98% accuracy, but on a robot head, not a walking body ([Frontiers in Neurorobotics 2026](https://www.frontiersin.org/journals/neurorobotics/articles/10.3389/fnbot.2026.1918275/full)).
- **Distinguishing the robot's own gait-contact forces from external ones.** This is the hard part on a walking robot without foot force sensors, because every footstep is a large "external" force.
- **Using the classification to pick absorb, yield, brace or descend.**

**Approach.** Build both estimators and compare them on identical simulated data:

- **(a) Deterministic.** A floating-base momentum observer using the MuJoCo model. Joint torques come from the PD law, as the G1 reports them from motor currents, with noise added. Foot contact forces are estimated from stance-leg torques. The external residual is the part not explained by gravity and the feet.
- **(b) Learned.** An MLP or temporal CNN over a 0.2 s history, with separate trunks per output head, a lesson from the hand-force MLP.

Most likely the learned estimator is better at classification and latency, and the observer is more interpretable and generalises out of distribution. A hybrid, with the observer's residual fed into the network, is the expected best.

## What is new here

Taken individually, each piece has a precedent. The combination has not been published:

1. **Disturbance-type-aware responses.** Detect and classify within about 100 ms, then absorb, yield, brace or descend accordingly. No humanoid work classifies impulse vs sustained vs self-contact and acts on it.
2. **Bracing that accounts for load capacity, with any body part.** Every bracing paper treats surfaces as rigid ([RecoverFormer](https://arxiv.org/abs/2604.22911), [Bracing for Impact](https://arxiv.org/abs/2505.11495), [Wang & Hauser](http://motion.cs.illinois.edu/papers/ICRA2018-Wang-HandContact.pdf)). None distinguishes a wall from a desk from a box from a chair on casters, and none considers the person behind the object.
3. **Compliant yield under sustained force combined with force-commandable walking.** FALCON adapts to sustained hand forces, and [FACET](https://arxiv.org/abs/2505.06883) tracks a commanded impedance. Neither switches into recovery or bracing when the force exceeds what can be absorbed.
4. **Recovery time as the objective, together with impact, people and smoothness.** Protective-fall work ([SafeFall](https://arxiv.org/abs/2511.18509), [FIRM](https://arxiv.org/abs/2511.07407)) minimises damage once a fall is certain. We minimise time back to the task, subject to safety.

## Path forward, in simulation, with exit gates

**Phase 0: platform (about 3 days).**

- Move the robot model to the G1 with Dex3 hands. The [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) unitree_g1 model with hands has 3-finger Dex3-style hands; check the licence and joint names.
- Hand shape is controlled through a few synergies (open palm, edge grip, fist), not 14 finger targets.
- Fine-tune calm-r3 on the new model, since the hands add mass.
- *Gate:* walking speed and push map within 10% of calm-r3. Hand contact geometry is valid (palm flat on a wall, fingers on a table edge).

**Phase 1: disturbance observer, L1 (about 1–2 weeks).**

- **Labelled data** from the GPU environment, plus the CPU harness for checks. Each clip records proprioception, commanded torques and IMU, labelled with the true external wrench per body group and its type. Disturbance families:
  - impulses of 0.03–0.2 s and 5–40 N·s on the torso, pelvis, shoulders and hands;
  - sustained ramp-hold forces of 1–5 s at 10–150 N;
  - hand loads (carry or pull, from the FALCON port);
  - the robot's own contact with objects (bumping a desk, leaning on a wall);
  - slips.
- **Negative cases**, for false alarms: speed and heading changes, hand reaching, standing up from a stop, uneven contact timing.
- **Estimators:** (a) momentum observer, (b) MLP or temporal CNN, (c) hybrid.
- **Metrics:** detection latency against impulse size; false alarms per 10 minutes of clean activity; type-classification accuracy against time since onset; wrench RMSE; time-to-fall prediction error.
- *Gate:* detect pushes of 15 N·s or more within 60 ms; fewer than 1 false alarm per 10 minutes; impulse vs sustained classified correctly in at least 90% of cases within 150 ms; time-to-fall error under 100 ms.

**Phase 2: response policy L3 with supports (about 2–3 weeks).**

- **Training environment** with primitive furniture: walls, desk or table, shelf, box, chair on casters, and a person proxy. Mass, friction, casters, height and distance are randomised. The robot starts walking, with or without a hand task.
- **Pushes and loads** come from the Phase 1 families, biased toward objects.
- **Inputs:** proprioception, the L1 estimate (the true value first, then the learned one), the object list with capacity, and person positions.
- **Actions:** joint targets, per-limb stiffness (5) and hand synergy (2 per hand).
- **Reward:** time-to-resume; settling; useful support contact within capacity; penalties for overload, object motion, vulnerability-weighted impact, person contact and jerk (calm-r3 levels). Episodes end only on head or torso hits.
- **Ablations:** no object list; geometry without capacity; fixed stiffness; no L1 input; rigid-surface reward (RecoverFormer-style).
- *Gate:* on the **S3 support benchmark** (wall, desk, box and caster chair at 0.4–1.0 m, pushes toward and away, with and without a person behind), the policy beats the torso-load walker and calm-r3 on falls plus impact plus time-to-resume. It must also load boxes and caster chairs less than the geometry-only ablation, which is the "wall but not box" test.

**Phase 3: sustained forces and compliant stopping (about 2 weeks).**

- Sustained pushes on the torso and pulls on the hands (a person guiding the robot, or a heavy cart).
- The policy should yield and stop compliantly, holding interaction forces under a target, and resume once the force is released. It should brace when the force exceeds what it can yield to.
- Add the FALCON hand-force task, so the robot carries or pulls while disturbed.
- *Gate:* yield force under the target; no fall at 20–120 N sustained; time-to-resume after release under 1 s; hand-task tracking kept under small disturbances.

**Phase 4: full system and benchmark (about 2 weeks).**

- L0–L4 together in the 36 furnished scenes, which stay held out from training.
- Mixed tasks: walking plus hand commands. Mixed disturbances: impulse, sustained, the robot's own contact, slips.
- Noisy object lists. A learned trigger with handover.
- **Baselines:** torso-load walker; calm-r3; walker plus the S1 supervisor; SafeFall-style protective policy; rigid-surface bracing.
- **Metrics:** falls; vulnerability-weighted impact; person contact, direct and via objects; object displacement; jerk; task completion and time-to-resume; needless interventions.
- Videos of every failure, with the matched comparison case.

## Open questions and risks

- **Footstep forces vs external forces.** Without foot force sensors, the observer has to separate them using stance-leg torques. This is the most likely place for the deterministic approach to struggle.
- **Reward hacking.** Always leaning or sitting, slow walking, or staying in recovery. The defences are reward for handing back upright, penalties for time in recovery, and open-floor episodes.
- **Simulation accuracy of the hand contact.** Dex3 fingertip friction and contact softness need checking. Palm bracing is more robust than gripping an edge, so begin with palm bracing.
- **Detector delay.** Results should be reported at 0, 50 and 100 ms of detection delay.
