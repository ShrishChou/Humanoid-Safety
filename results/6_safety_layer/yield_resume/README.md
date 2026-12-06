# Yield and resume: can a walking G1 briefly change its response to a disturbance, then keep walking?

**Question.** The Dex3 walker walks its route normally. When a disturbance comes, an onboard controller briefly changes how the body responds, then hands back. Does that keep a nearby person below the contact threshold, keep the robot upright, *and* let it resume walking in the same trial?

Code: `src/hsafe/yield_resume.py` and `scripts/yr_*.py`.

## Setup

**States.** S0's 512 walking states (0.4 m/s), with objects and people present from t = 0:

- **support only:** wall, desk, box or caster chair;
- **person beside the route;**
- **person behind a box or chair.**

The disturbances are shoves of 20 or 35 N s and 2 s pushes of 60 or 120 N, from the left or back-left. The walker walks to 0.4 s before onset; every branch continues from that saved state under the same disturbance.

**Branches.**

| branch | what changes during the window |
|---|---|
| ordinary walking | nothing |
| stop | task command 0 m/s, then back to 0.4 m/s |
| soft | P-gain scaled by s on all joints, or on legs and waist, then ramped back to nominal over 0.3 s |
| stop + soft | both |

**Window.** It starts at the trigger and ends a hold time after the disturbance ends.

**Triggers.**

| trigger | starts at | disturbance "ends" when |
|---|---|---|
| known push time | the push onset | the push ends |
| force estimator | the momentum observer (Phase 1, robot-only model, G1 sensor-noise model) first reports \|F\| ≥ 35 N | the observer last reported it |

**Pass, in one trial.** Over 5 s after onset:

1. the person never takes more than 140 N, directly or through a pushed object;
2. no fall and no damage;
3. the robot resumes walking: ≥ 0.2 m/s forward over the final second.

Standing still fails. Total progress is reported but not required, because a 2 s push legitimately displaces the robot: upright ordinary walking under 60 N has a median progress of 0.46 m. An earlier version of the rule also required 1.1 m of progress; it was dropped for this reason before any branch was compared.

**Tuning vs test.** Each branch's parameters were chosen on the onsets at 2.0 and 2.2 s, from a grid of:

- stop speed 0 or 0.2 m/s;
- stiffness 0.3, 0.5 or 0.7, on all joints or on legs and waist;
- hold 0.3 or 0.8 s.

All numbers below are on the **held-out onsets** (2.1 and 2.3 s): 256 states, 128 shoves and 128 pushes. The chosen settings were:

| branch | chosen setting |
|---|---|
| stop | 0 m/s, hold 0.8 s |
| soft | 0.7 on all joints, hold 0.8 s |
| stop + soft | both of the above |

A capped stop (at most 0.5 s from the trigger) was added after the grid; it is reported separately.

## Results

![shoves vs pushes](figures/shoves_vs_pushes.png)

### Shoves: yes. A brief stop keeps people safer and the robot keeps walking

| shoves, held-out (n = 128, 64 with a person) | pass | person > 140 N | fell | resumed | contact starting after the stop |
|---|---|---|---|---|---|
| ordinary walking | 76% | 41% | 0% | 95% | — |
| stop, known push time | **88%** (better in 17 states, worse in 2; p < 0.001) | **20%** | 0% | 98% | 11% (harmful: 0%) |
| **stop, force estimator** | **84%** (14 better, 4 worse; p = 0.03) | **25%** (avoided in 11, caused in 1; p = 0.006) | 1% | 94% | 9% (harmful: 3%) |
| stop + soft, force estimator | 81% (p = 0.12) | 30% | 2% | 96% | 5% |

- **The estimator fires in time.** It detected every disturbance. Median latency is 30–40 ms on shoves and 200–260 ms on pushes. There were zero false alarms in 20 minutes of undisturbed walking; the observer's undisturbed peak was 18 N (median), against the 35 N threshold.
- **Both kinds of person contact drop:**
  - person beside the route, direct hits above 140 N: 44% → 28%;
  - person behind furniture, the furniture pushed into them above 140 N: 38% → 22%.

  So stopping does not just postpone the contact.
- **Delayed contact.** In 9% of person shove trials, the first contact begins only after the stop ends, as the robot resumes; 3% of trials end harmful that way. Capping the stop at 0.5 s makes this worse: late contact 30%, late harmful 14%.
- **Cost to the task.** Back to 0.3 m/s at a median 2.5 s after onset, against 1.75 s for ordinary walking.
- **Robustness.** A second run with a different sensor-noise draw for the estimator gave 83% pass, 27% person harm and 1% falls for the stop.

### Sustained pushes: no. Stopping is the wrong response

| pushes, held-out (n = 128) | pass | person > 140 N | fell | resumed |
|---|---|---|---|---|
| ordinary walking | 34% | 55% | 44% | 47% |
| stop, force estimator | 23% (7 better, 21 worse; p = 0.01) | 62% | 45% | 30% |
| stop + soft, force estimator | 14% (p < 0.001) | 48% | 57% | 20% |

- A stopped robot is shoved for the whole 2 s, then struggles to restart.
- The 120 N push makes the walker fall in about 81–88% of trials whatever the branch: beyond any brief intervention.

**Telling shoves from pushes is not yet reliable from the observer alone.** At 35 N, the time above threshold is 0.24–0.78 s for 35 N s shoves and 0.44–0.90 s for 60 N pushes. A fixed cap on the stop (0.5 s) was the classifier-free alternative: on all states it reduced person harm (48% → 38%; avoided in 24, caused in 11; p = 0.04) but did not improve pass (p = 0.76), and it adds delayed contact.

### Softening the untrained walker is not viable

The plain walker was not trained to work at reduced stiffness:

- **at s ≤ 0.5:** it fell in every tuning trial;
- **at s = 0.7, the mildest setting:** it falls more than ordinary walking (better in 0 states, worse in 36 with the known push time) and passes less (45% vs 55%, p < 0.001).

Lower stiffness only helps a policy trained for it. C3 was, but it lost the ability to walk.

## What this establishes

- **A first working capability.** A walking G1 detects a shove with the force estimator in about 40 ms, stops briefly, and resumes walking in the same trial. Pass rate rises from 76% to 84% and harmful person contact falls from 41% to 25%, with no extra falls. The brief stop removes part of the dangerous recovery step.
- **Not solved:**
  - **sustained pushes**, where stopping hurts. This needs a different response: walk with the push, brace, or a learned reflex, plus a shove/push distinction better than threshold duration;
  - **the remaining 25% of shove trials that harm the person.** Some cannot be avoided by any branch tested;
  - **the 120 N push**, which needs controlled descent;
  - **compliance from an untrained walker:** stiffness changes must be trained into the policy.

## Caveats

- 140 N is a simulation threshold (ISO/TS 15066 quasi-static chest), not a validated injury boundary. The person proxy is a stationary soft capsule.
- One walker, one physics engine, one set of layouts. The trigger's false-alarm check covers 20 minutes of walking on an empty floor only.
- "Resumed" is judged 3 s after the longest push ends. A slower restart would count as failing.

## Files

- `grid/`: rows for every branch with the known push time (raw rows not in git).
- `estimator/`: rows for the force-estimator trigger (deterministic per-state noise seed).
- `estimator_unseeded_superseded/`: the first estimator run. Its per-process noise seed cannot be replayed exactly, so it is kept only as a noise replicate.
- `fa/`: false-alarm runs.
- `summary.json`: all tables, including by family and disturbance.
- `figures/`: the figure above.
- `videos/` (not in git): six side-by-side clips from identical states. The panels are ordinary walking, stop (estimator), stop (known push time) and stop + soft (estimator). An orange tag shows when the intervention is on. Every replay matches its benchmark row exactly.
  - `00`: shove, person beside: walking hits (525 N), the stop passes.
  - `01`: shove, person behind a box: walking shoves the box into them (471 N), the stop passes.
  - `02`: shove: every branch still hits.
  - `03`: delayed contact after the stop ends.
  - `04`: 60 N push: the estimator-triggered stop falls; walking passes.
  - `05`: 120 N push: softening falls.
