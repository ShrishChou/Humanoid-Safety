# 7 · Transferable supervisor — first handoff

Brief: build a supervisor that observes frozen G1 policies only through the actuator and sensor interface. It
must detect disturbances and sensor faults and choose an intervention. This first handoff covers the registry, admission replays, the
exact evaluation split, false-alarm and detection curves by walker, fault confusion, closed-loop rescue versus
induced-failure counts, and throughput. Everything runs on CPU MuJoCo. Machine-readable versions:
`handoff.json`, `registry.json`, `splits.json`, `shadow/summary.json`.

**Main finding:**
- The momentum observer at its Dex3-calibrated threshold (35 N) transfers to a second, independently trained walker
  (SUMO), giving 0 false alerts in 1.9 h with detection matching Dex3's.
- It partly transfers to APEX walk (4.8 false alerts per hour).
- It does not transfer to a motion tracker performing new behaviours (SuperMimic, 431 per hour). This is driven by
  running, jumping and deliberate ground contact rather than by the new controller as such.
- The constant-velocity surprise detector is far weaker on every controller, so the force observer is retained.

## Status by work package

| WP | Status |
|---|---|
| WP1 reproduce Dex3 walking at `4c6f440` | **done.** 3,072/3,072 rows identical on rerun. Walk 141/256 and pause 137/256 on the test onsets. Person present in 128 cases (64 beside, 64 behind) |
| WP2 admit Dex3, a second walker and one tracker | **done for Dex3, SUMO and SuperMimic. APEX walk is provisional.** See Admission |
| WP3 paired clean, hazard and sensor-fault episodes | **done for 4 controllers** (clean, disturbed and 4 sensor faults). Novelty episodes beyond SuperMimic's behaviours are not built |
| WP4 causal expectation model | not started |
| WP5 calibration split and zero-shot evaluation | **done for the two detectors here**: thresholds frozen on Dex3 calibration, scored zero-shot on all controllers |
| WP6 sensor health | fault confusion measured (below); no health monitor yet |
| WP7 shadow-mode selector | not started; closed-loop counts for the existing pause intervention only |
| WP8 action expansion | not started |
| WP9 final table | not started |

## Registry (`registry.json`)

The registry has 22 entries: 21 distinct weight hashes in 7 families. Each entry records the source revision, weight hash, licence, joint mapping, gains,
rate, history, reference clock and interventions. Admitted:

| Slot | Controller | Native simulator | Admission |
|---|---|---|---|
| 1 | Dex3 walker (project) | mjlab MuJoCo = harness | native |
| extra | SUMO velocity walker (MIT) | mjlab MuJoCo | native on its own model; on the Dex3 model this is an embodiment shift (label kept) |
| 20 | SuperMimic LAFAN1 tracker, ckpt 40000 (MIT; LAFAN1 CC BY-NC-ND) | MuJoCo-Warp / Newton | **native replay: 40/40 clips**, mean normalised return 0.8689 vs published 0.8696, max abs diff 0.016, 0 terminations (published 0). **On the Dex3 model: 20/40 clips terminate**, mean return 0.567 |
| 2 | APEX walk (BSD-3) | Isaac Lab 1.3 / Isaac Sim 4.2, PhysX | port runs and matches every checkable part of the contract. It has **not been compared against native Isaac Sim** (needs the Isaac Sim 4.2 container), so its results are provisional. Clean: 5 falls in 240 × 30 s episodes |

Not yet usable:
- APEX crawl, climb, lie-down and stand-up have been acquired but not ported.
- MimicX (9) and GEAR-SONIC (3) have not been acquired.
- GeorgiaTech ImitationLab-G1 is listed as the replacement candidate.

## Exact evaluation split (`splits.json`)

- **Yield and resume (closed loop).** The states are 16 layouts × 8 disturbances × 4 onsets while walking at 0.4 m/s.
  Onsets 2.0 and 2.2 s are for tuning; onsets 2.1 and 2.3 s are the 256 test states.
- **Shadow detection:**
  - calibration is Dex3 clean episodes with `i % 4 == 0` (60 × 30 s, 0.48 h after the first 1 s). It fits σ, the thresholds
    and persistence, which are then frozen;
  - the pre-registered budget is 1 false alert per hour on calibration. Thresholds: observer 35 N, surprise 6;
  - sensor faults (dropout, freeze, bias, lag) are applied to clean `i % 4 == 1` episodes of every controller and to every
    disturbed episode, starting 0.3 s before onset (or at 1 s on clean episodes) and lasting 2 s;
  - everything else is test.
- **Holdouts:**
  - new controller, familiar behaviour: SUMO and APEX (provisional);
  - new controller, new behaviours: SuperMimic;
  - *new behaviour on a familiar controller is not available*: Dex3 has one behaviour family. This needs a second Dex3
    skill, or two controllers that share behaviours.
- **Disturbed episodes.** Each controller gets 64: shoves of 20 and 35 N·s and pushes of 60 and 120 N lasting 2 s, at the torso centre
  of mass, from 4 directions at 4 onsets. SuperMimic cycles walk1, run1, dance1 and jumps1; all four track without
  termination on the Dex3 model.
- **Exclusions from false-alarm exposure.** An alert during a real failure is not a false alarm, so clean episodes where the controller
  failed are excluded and listed: APEX episodes 10, 143, 181, 195 and 230 (falls), and 10 SuperMimic clips that terminated. No disturbed episode fell
  before onset.

## False alarms and detection by walker (frozen thresholds, zero-shot)

False alerts are counted per hour of clean test operation, with exact Poisson 95% CIs. Detection is the fraction of disturbed
episodes with an alert within 100, 200 or 500 ms of onset.

| Controller | Clean h | Observer FA/h [95% CI] | Obs. det ≤200 ms / ≤500 ms | Obs. median / p90 latency | Surprise FA/h | Surprise det ≤500 ms |
|---|---|---|---|---|---|---|
| Dex3 (test) | 1.45 | 0 [0, 2.5] | 0.59 / 0.97 | 155 / 265 ms | 0 | 0.05 |
| SUMO | 1.93 | 0 [0, 1.9] | 0.42 / 0.95 | 225 / 355 ms | 0 | 0.11 |
| APEX walk (provisional) | 1.89 | 4.8 [2.2, 9.0] | 0.61 / 0.94 | 175 / 285 ms | 5.3 | 0.14 |
| SuperMimic | 0.49 | **431 [375, 493]** | 0.56 / 0.98 | 145 / 322 ms | 199 | 0.22 |

Observer detection within 200 ms, with median latency, by disturbance:

| Disturbance | Dex3 | SUMO | APEX | SuperMimic |
|---|---|---|---|---|
| 20 N·s shove | 0.88 (50 ms) | 0.81 (45) | 0.81 (45) | 1.00 (45) |
| 35 N·s shove | 1.00 (35) | 0.81 (50) | 0.94 (50) | 1.00 (35) |
| 60 N push | 0.00 (265) | 0.00 (340) | 0.00 (265) | 0.00 (315) |
| 120 N push | 0.50 (200) | 0.06 (230) | 0.69 (190) | 0.25 (245) |

Interpretation:
- **Shoves are caught in 35–50 ms on every controller.** Sustained pushes take longer because the force ramps up, and a
  60 N push is never caught within 200 ms.
- **Choosing a threshold per controller for 1 false alert per hour** would give:
  - SUMO 30 N, with detection within 200 ms of 0.45;
  - APEX 90 N, with detection within 200 ms falling to 0.28;
  - no observer threshold in the grid (up to 160 N) for SuperMimic.
- **SuperMimic false alerts by behaviour family** (`shadow/supermimic_false_alerts_by_behaviour.json`; per hour at 35 N, then at 90 N):

  | Behaviour family | At 35 N | At 90 N |
  |---|---|---|
  | walking (12 clips) | 36 | 0 |
  | dance | 384 | 17 |
  | jumps | 651 | 0 |
  | run and sprint | 1383 | 0 |
  | fall-and-get-up | 1312 | 1159 |

  Only 37 of the 212 alerts fall within 0.5 s of deliberate non-foot ground contact. The rest come with high-acceleration motion.
  Fall-and-get-up stays high at any threshold because the contact really is an external force. Separating it needs
  an expected-contact model (WP4), not a threshold.
- **The constant-velocity surprise detector**, σ fitted on Dex3, detects almost nothing within 200 ms on any controller, and it still alarms
  on SuperMimic. The brief says to retain the force observer if it performs equally well; it performs better, so it is retained as the baseline WP4 must beat.

## Fault confusion (observer at 35 N; `shadow/summary.json → fault_confusion`)

Each fault lasts 2 s. The table gives the fraction of clean (fault-only) episodes with an alert, then detection within 200 ms when the fault coincides with a
disturbance (compare no fault: Dex3 0.59, SUMO 0.42, APEX 0.61, SuperMimic 0.56):

| Fault | Dex3 | SUMO | APEX | SuperMimic |
|---|---|---|---|---|
| dropout (zeros) | **1.00** · 0.25 | **1.00** · 0.25 | **1.00** · 0.00 | **1.00** · 0.28 |
| freeze (hold last) | 0.02 · 0.17 | 0.03 · 0.38 | 0.29 · 0.14 | 0.00 · 0.31 |
| bias | 0.00 · 0.62 | 0.00 · 0.39 | 0.00 · 0.58 | 0.00 · 0.55 |
| lag | 0.00 · 0.52 | 0.00 · 0.42 | 0.00 · 0.45 | 0.00 · 0.50 |

- A dropout always looks like a disturbance to the observer, so it is a guaranteed false alarm. A sensor-health check (WP6) has to
  gate the observer before any intervention.
- A freeze silently blinds the observer: it rarely alarms, but detection of a real disturbance drops to 0.14–0.38.
- Bias and lag are mostly benign at this magnitude.
- The surprise detector never alarms on faults, because it barely alarms at all.

## Closed loop: rescues versus induced failures (paired, identical states, 256 test states)

The intervention is "pause for 0.8 s, then resume", triggered by the observer. A case is **rescued** if walking fails and the intervention passes;
it is **induced** if walking passes and the intervention fails. Pass means no person contact, no fall, no damage, and
speed back to at least 0.2 m/s. p is a two-sided sign test on rescued against induced.

| Walker | Disturbances | Walk pass | Pause pass | Rescued | Induced | p | Person contact prevented / introduced | Falls prevented / introduced |
|---|---|---|---|---|---|---|---|---|
| Dex3 | shoves (128) | 97 | 107 | 14 | 4 | 0.03 | 11 / 1 | 0 / 1 |
| Dex3 | pushes (128) | 44 | 30 | 7 | **21** | 0.01 | 9 / 14 | 5 / 7 |
| SUMO | shoves (128) | 81 | 91 | 12 | 2 | 0.01 | 5 / 3 | 8 / 1 |
| SUMO | pushes (128) | 3 | 5 | 4 | 2 | 0.69 | 6 / 2 | 6 / 4 |

Trigger latency (median) is 40 ms on Dex3 shoves, 80 ms on SUMO shoves, and 220 and 320 ms on pushes.

Pausing transfers as a shove response; on both walkers it rescues significantly more cases than it breaks. Under a sustained push, Dex3 is
better off continuing to walk. SUMO on the Dex3 model almost never survives a sustained push (3/128), whether or not it pauses: this is
the embodiment shift, not the supervisor. The intervention needs to be chosen by disturbance type, which is the WP7 selector. A capped variant
(`max0.5`) is in `handoff.json`.

## Throughput (one CPU core)

| | Per control step (50 Hz) | Speed vs real time |
|---|---|---|
| Dex3, SUMO and APEX policy plus physics (stream recording) | 0.7–0.8 ms | about 28× |
| SuperMimic policy plus physics | 5.5 ms (native admission 5.7 ms) | about 3.6× |
| Momentum observer replay | 5 ms (1.25 ms per physics step) | about 4× |

Streams: Dex3, SUMO and APEX take about 1.1 s per 30 s clean episode; SuperMimic takes 16.5 s per 60 s clip. Scoring all faults on 19 streams takes 1–2.5 min.

## Videos (`videos/`, git-ignored; index in `videos_index.json`)

The videos are kinematic replays of the recorded episodes, with both detector scores, their thresholds, the true force and alert onsets drawn underneath.
For each controller they show:
- the worst clean false alarm;
- a 35 N·s shove from the left;
- the slowest-detected 60 N push;
- APEX clean falls and SuperMimic tracking failures on the Dex3 model;
- a sensor fault that alarms with no disturbance.

`scripts/shadow_render.py`, run on a GPU node with `slurm/shadow_render.sbatch`.

## Missing information and next steps

1. **APEX native comparison.** It needs the Isaac Sim 4.2 container, about 15–20 GB on scratch. Until then APEX numbers are provisional.
2. **New behaviour on a familiar controller.** This split cannot be built from the current roster. It needs a second Dex3 behaviour, or MimicX or SONIC
   (not acquired).
3. **WP4 expectation model.** The observer's failure on SuperMimic is a missing model of expected contact and acceleration. This is the
   motivated next step; the observer at 35 N is the bar to beat.
4. **WP6 and WP7.** A sensor-health gate (dropout and freeze) and a disturbance-type selector (pause for shoves, keep walking for pushes).

## Reproduce

```
sbatch slurm/shadow_streams.sbatch                      # CTRL, KIND, NSH env; writes ~/orcd/scratch/hsafe_streams/<ctrl>
sbatch --export=ALL,CTRL=<ctrl> slurm/shadow_score.sbatch
.venv/bin/python scripts/shadow_eval.py --stage summarize
sbatch slurm/admit_supermimic.sbatch; sbatch slurm/admit_supermimic_dex3.sbatch
sbatch slurm/yr_estimator_sumo.sbatch
.venv/bin/python scripts/build_registry.py && .venv/bin/python scripts/handoff_report.py
```
