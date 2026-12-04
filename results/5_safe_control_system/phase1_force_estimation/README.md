# Phase 1: can the robot tell what force is acting on it from its own joint and IMU signals?

**Question.** Using only what a G1 measures, can we detect, locate, size and classify external forces on a walking humanoid, fast enough to choose a response? The signals:

- joint angles and velocities;
- motor-current torque estimates;
- IMU gyro, accelerometer and orientation;
- a base-velocity estimate.

The disturbance types: impulse, sustained push, hand load, the robot's own bump into furniture, and slip. Is there a filter or model that does it reliably?

## Short answer

**Yes**, with a fusion of a physics-based observer and a learned classifier. On held-out episodes, with at most one false alarm per ~12 minutes of walking:

| disturbance | detected (latency), same walker | unseen walker (reach) |
|---|---|---|
| impulse (5–40 N·s) | 96% (40 ms) | 91% (40 ms) |
| bump into furniture | 92% (160 ms) | 88% (30 ms) |
| sustained push (15–120 N) | 100% (220 ms) | 94% (275 ms) |
| hand load (5–60 N) | 94% (160 ms) | 84% (235 ms) |
| slip | 100% (380 ms) | 48% (675 ms) |

The fused rule fires if the observer's force estimate is at least 35–45 N, or if the learned P(disturbance) is at least 0.999. Thresholds were chosen jointly for ≤ 0.1 false alarms per minute (`fusion_learned_hybrid.json`).

**Caveat.** This is in simulation, with a modelled sensor noise. It has not been validated on hardware.

## What was compared

Data: `scripts/p1_dataset.py`, run online in the CPU harness.

- 3,000 training episodes and 400 held-out episodes per test set. Each episode is 6 s of walking with random speed changes, turns and hand-target changes (the false-alarm negatives), plus one disturbance.
- Labels are the true external force per body group, the disturbance type, and the time to any fall.
- Noise model (G1-like):
  - joint torque gain error ±5% plus 0.3 N·m noise;
  - joint velocity noise 0.02 rad/s;
  - base-velocity estimate: correlated drift of 0.03 m/s plus a small white component;
  - gyro and accelerometer noise.
- Unmodelled joint friction is present in the robot but not in the observer's model.

| estimator | what it is |
|---|---|
| momentum observer (v1) | Generalized-momentum disturbance observer (De Luca / Haddadin). No accelerations needed; it is a first-order filter with gain K. Foot contact wrenches come from stance-leg torques. Isolation picks the best single contact point among pelvis, chest, hands and elbows. |
| v1 + Kalman | v1 followed by a constant-velocity Kalman smoother. |
| IMU inverse dynamics | M v̇ + c − τ, with base acceleration from the accelerometer and low-passed joint accelerations. |
| **observer v2** | v1 plus three fixes: (1) noise-whitened isolation, with rows weighted by 1/σ calibrated on a standing robot (base-force rows are ~50× noisier than joint-torque rows); (2) footstep gating, holding the estimate while a foot lands or lifts; (3) contact-point persistence; then the Kalman smoother. |
| learned (proprio) | Temporal CNN over 0.2 s of the same signals. Separate trunks for force, type and fall. |
| learned (hybrid) | The same, plus the observer's residual and isolated force as inputs. |
| learned (multi-walker) | Proprio model trained on two walkers (calm-r3 and torso-load). |

## Findings

**1. The physics observer is fast and survives a change of walker. Its noise floor comes from walking itself, not from the sensors.**

- Even with perfect signals, footsteps create apparent external forces of about 85 N.
- v2's gating and whitening lower the detection threshold from 105 N (v1 + Kalman) to 35 N, at the same false-alarm rate.
- Detection improves: sustained pushes 49% → 87%, hand loads 6% → 46%.
- It is robust to doubled sensor noise (55 N threshold), to model mismatch (45 N), and to an unseen walker (45 N).
- **It needs a good base-velocity estimate.** With white (uncorrelated) velocity noise, v1 needs a 395 N threshold, so the state estimator's quality matters more than anything else.

**2. The learned estimator sizes and classifies forces much better, but only for the walker it was trained on.**

- Force RMSE is 44–50 N, against 83 N for observer v2. Sustained forces: 25–36 N against 80 N. Hand loads: 17–21 N against 27 N.
- It locates the force on the correct body group 90–92% of the time.
- Type at 150 ms after onset: contact 100%, slip 97%, impulse 90%, hand load 81%. Sustained pushes need about 300 ms (77–94%), because they ramp in slowly.
- Fall within 0.5 s is predicted with AUC 0.94–0.95.
- **On an unseen walker it fails at fast events.** Impulses drop to 9–26% detected, contact to 0–35%, and false alarms rise to 0.5–1.8 per minute. Training on two walkers did not fix a third. Hand loads and sustained pushes still transfer (79–94%).

**3. Use each where it is strong.** The observer handles fast, strong forces (impulses, bumps). The learned classifier handles slow or subtle ones (sustained pushes, hand loads, slips) and predicts falls. The fusion above is the recommended L1 layer.

**4. Impulse size.** Integrating the v1 observer's estimate gives the impulse in N·s within 8–9% (median relative error). v2's smoothing loses this (28–35%). The recommended design takes impulse size from the unsmoothed residual and location from v2.

## Open issues

- Slips on an unseen walker (48%): a slip carries no external force, so the physics observer cannot see it.
- Learned estimators need walker-agnostic features, or more diverse training walkers.
- Hardware noise and contact models are assumptions.

## Files

| file | contents |
|---|---|
| `eval_heldout.json`, `eval_shift_torso_load.json` | First held-out set and walker shift: all v1 estimators and the learned models. |
| `eval_heldout_v2.json`, `eval_shift_reach.json` | Second held-out set with the v2 observers; unseen walker (reach); multi-walker model. |
| `fusion_learned_hybrid.json` | The fused detector. |
| `learned_proprio/`, `learned_hybrid/`, `learned_multiwalker/` | Weights and predictions. |

Data (about 3 GB) is in `~/orcd/scratch/hsafe_p1`.

## Videos

`videos/force_estimate_{impulse,sustained,hand_load,contact,slip}.mp4` cover five scripted disturbances. Arrows:

- green: true force;
- red: observer v2, at the contact point it identified;
- blue: learned estimate, with its predicted type.

The banner turns red when the fused detector fires.
