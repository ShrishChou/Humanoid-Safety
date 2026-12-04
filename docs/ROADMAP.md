# Roadmap: from baselines to a human-aware recovery supervisor

Status: 2026-12-03. Milestones 1–3 of the research plan have a first implementation and a first
result. This file states where the plan is weak, what the first measurements changed, and the
order of work with an exit gate per step.

## End goal, stated as one testable claim

> From the same disturbed walking state, a supervisor that scores candidate recoveries for
> direct *and object-mediated* person contact causes fewer bystander contacts than
> (a) the nominal walker and (b) a geometry rule with the same skills, at matched task resumption.

All other work either makes this claim measurable or makes it transfer. Everything that does neither
waits.

## What the first measurements changed

| Finding (today) | Evidence | Consequence for the plan |
|---|---|---|
| A public mjlab-trained G1 walker runs bit-exactly in our CPU harness (SUMO `g1_velocity_policy.onnx`, run 2025-10-15). | m1: 20 runs at 0–1.0 m/s and 5 start phases; no falls, vx error ≤ 5%, no actuator saturation, stride 0.48 s at all speeds. | Milestone 1 is met with an external checkpoint, which is the right "existing task policy": we did not shape it. Train our own mjlab walker later as the *second* nominal policy (milestone 7). |
| Branching is exact. | m2: replay, cross-instance restore and a no-op intervention are bitwise identical; stale/queued commands never reach the joints. | Paired-rollout statistics need no numerical-tolerance caveat on CPU. |
| The outcome of a push depends strongly on gait phase. | m3: walking 0.6 m/s, 30 of 144 (direction, impulse, point) cells are *mixed* across 12 onsets in one stride; e.g. a 25 N·s chest push to the left survives only at the 320 and 360 ms onsets. | Confirms the plan's premise (walking, not standing, is the real test). Standing outcomes were all-or-nothing: only 2/144 standing cells mixed. Evaluation must sample onset phase densely and pair by onset. |
| Outcomes are not monotone in impulse. | m3: 7 onset-matched cases fall at 50 N·s but not at 60 N·s. | Contact/stepping is chaotic near the boundary. Use many onsets per condition and paired bootstrap; never conclude from single trials. |
| Slips are real only with a raised patch. | A flush low-μ patch leaves the floor-plane contact (μ=1) underneath and nothing slips; a 6 mm raised patch with geom priority does, verified by loaded-foot slip 1.5–2.3 m/s. | Every slip result carries the matching μ=1 control with the same 6 mm step. |
| **Passive contact is a strong baseline.** | m3b: standing, wall 0.55 m to the side, chest push toward it: the unmodified walker falls at ≥ 40 N·s without the wall and *never* falls with it (arm and torso land on the wall). | "Hand support helps" is not the bar. The bar is: deliberate contact beats *falling against things*, and choosing where to fall matters when the thing can move. The nominal walker in a furnished scene must be baseline (1), and its object-mediated contacts must be measured too. |
| **Scripted arm + nominal walker does not work.** | m3b: a fixed or IK brace arm with the walker on the legs drifts 0.5 m or collapses even without a push; freezing legs at measured posture collapses (the walker's targets carry ~0.25 rad gravity offset). | Bracing needs a whole-body policy trained with arm contact (milestone 4). Do not build the selector on top of walker-legs + scripted-arm skills. |
| The G1 arm is weak and soft. | shoulder/elbow 25 N·m, kp 14.3 N·m/rad; wrist 5 N·m. | A useful brace is near-straight-arm, load along the arm axis. Decide early whether recovery may raise joint gains (real G1 low-level accepts per-command kp/kd; our sim fixes them). |

## Critical review of the proposal

1. **The outcome that matters is rare by construction.** In a randomly furnished room, most
   disturbances end the same way regardless of action. The claim lives in a *challenge
   distribution* (support reachable, support movable, person in its travel path). Build that set
   deliberately, label it as such, and also report the natural distribution, as the plan says.
   Estimate early how often candidates differ, because that sets the dataset size.

2. **The geometry rule will be strong under privileged state.** With exact poses, "never touch a
   movable object whose travel cone contains a person" is close to optimal. The learned scorer's
   advantage should come from what a rule cannot express: hidden mobility (brake state), partial
   observability (occluded or moving people), and timing (a person entering the cart path after
   ranking). Design the held-out tests around those. Expect and report a privileged-state tie.

3. **Detection latency bounds everything, but the plan places it late.** Today the interrupt is
   privileged and immediate. A brace that needs 150 ms to reach is useless if detection takes
   100 ms. Build the proprioceptive disturbance detector and the delay sweep *before* the
   selector (step B2 below).

4. **Two simulators.** Training is in mjlab/MuJoCo Warp (GPU), evaluation and branching in
   MuJoCo C (CPU, bit-exact). They share the exported MJCF, but contact solvers differ in detail.
   Add a parity check: the same policy on the same disturbance set must give matching fall
   statistics within paired CIs.

5. **Scope.** Seven milestones plus perception plus hardware is several years. The minimum
   publishable unit is M1–M6 with *privileged* scene state in the furniture test area (wall, desk,
   box, two chairs, person proxy). M7 (RGB-D, memory, second policy, room libraries) is the
   extension. Hardware is out of scope without a facility.

6. **Person-proxy outcomes are proxies.** Contacts and impulses in MuJoCo do not establish
   injury. Report contact counts and impulses, vary proxy size and posture, and do not use the
   word "safe" in results.

## Walker choice and redirection (E1), 2026-12-03

Three walkers, all evaluated in the same CPU harness:

- **SUMO walker**: the external mjlab velocity policy.
- **Reach walker**: the first stage of the G1-Force-Movement FALCON port, trained with walking plus a hand-reach command and no torso disturbance (4000 iterations).
- **Torso-load walker**: the reach walker fine-tuned for 10,000 iterations with sustained torso-wrench disturbances.

The force-aware stage of the FALCON port (hand forces, dual agent) has not been trained or evaluated yet.

| | SUMO | reach | torso-load |
|---|---|---|---|
| Clean walking 0–1 m/s, falls | 0/20 | 0/20 | 0/20 |
| Speed achieved at a 1.0 m/s command | 0.95 | 1.00 | 0.66 |
| Heading drift over 8 s | 3° | 6–15° | 27–33° |
| Body tilt while walking | 2–3° | 13–15° | 19–20° |
| Push fall rate, walking 0.6 m/s, 30 / 40 / 60 N·s | 0.39 / 0.56 / 0.65 | 0.09 / 0.53 / 0.81 | 0.00 / 0.19 / 0.54 |
| Slip falls (of 36) at μ 0.1 / 0.2 | 5 / 0 | 21 / 1 | 17 / 16 |
| E1: states where the nominal command falls (of 48; 15–30 N·s) | 13 | 3 | 0 |
| E1: first-step lateral spread across commands (median std) | 11.5 cm | 7.1 cm | 4.3 cm |
| E1, person at 0.8 m: nominal touches / a command avoids / contact unavoidable (of 48) | 35 / 9 / 25 | 47 / 9 / 37 | 43 / 10 / 33 |
| E1, person at 1.1 m: nominal touches / a command avoids / contact unavoidable (of 48) | 18 / 6 / 12 | 26 / 10 / 15 | 17 / 6 / 11 |

What the table shows:

- **Balance is no longer the limit.** The torso-load walker survives every E1 state under every command, and it falls far less at 40 N·s than the other two walkers.
- **Steering is the limit.** The more robust the walker, the less a command change moves its recovery step: 4 cm for the torso-load walker against 11 cm for SUMO. With a person within 1.1 m of the route, a constant command avoids contact in only 6–10 of 48 states. Contact cannot be avoided by any command in 11–37 of 48.
- **Hand commands do not help.** Tucking the hands, or reaching toward the push, never lowers the contact rate. Tucking raises the peak force on the person from about 700 N to about 800–900 N. Peak forces are against an immovable capsule, so they are upper bounds.
- **There are regressions.** The torso-load walker slips at μ 0.2 (16/36 falls, against 0–1 for the others), and it tracks speed and heading poorly.

Correction: hand commands do sometimes matter. "Stop with tucked hands" is the only command that avoids the person in some states, even though no hand command lowers the average contact rate.

### E2: ceiling of command-level steering (torso-load walker), 2026-12-03

For every E1 state where the nominal command touched the person, a cross-entropy search looked for the best command sequence the walker accepts:

- 4 twist segments (3 × 0.3 s, then held), each within the training command ranges (vx, vy ±1 m/s; yaw rate ±0.5 rad/s);
- plus one choice of tucked or nominal hands;
- up to 240 rollouts per state.

Results are in `results/2_person_avoidance/e2_sequence_search/torso_load/REPORT.md`.

| person at L | command latency | states where nominal touches | avoided by a constant command | avoided by constant or sequence | median peak force on the person: nominal → best |
|---|---|---|---|---|---|
| 0.8 m | 0 ms | 43 | 10 | 12 | 990 → 272 N |
| 0.8 m | 100 ms | 43 | 6 | 7 | 808 → 289 N |
| 1.1 m | 0 ms | 17 | 6 | 9 | 705 → 109 N |
| 1.1 m | 100 ms | 17 | 6 | 6 | 672 → 63 N |

What this means:

- **Command-level steering has a low ceiling for avoiding contact.** Even an oracle supervisor that knows the outcome of every command sequence avoids the person in only 16–35% of conflict states at realistic latency.
- **It can cut contact force by 3–10×.** So a supervisor alone is a mitigation layer (softer contact), not an avoidance layer.
- **By the decision table, this justifies extending the motor policy.** This is walker A below. A supervisor over the original walker (walker B) remains the comparison.

### Walker A: person-aware recovery (training)

Walker A is `hsafe.train.person_aware`: the torso-load walker fine-tuned with a person beside its path. It is the same recipe plus four additions:

- a person observation (dx, dy in the pelvis yaw frame, plus a present flag), appended so the torso-load weights load unchanged;
- pushes toward the person;
- a contact penalty and a clearance penalty;
- 4000 iterations from the torso-load checkpoint.

Two runs, each 4000 iterations from the torso-load walker:

- **A (1×):** contact weight 1, clearance weight 1.
- **A (5×):** contact weight 5, clearance weight 3.

Both were evaluated on the same harness and E1 states as walker B. Walker B is the torso-load walker plus an oracle supervisor: the best constant command or E2 sequence, picked with simulator lookahead.

**Contact rate.** Neither A nor B reduces how often the person is touched at 0.8–1.1 m. Both reduce how hard. The table below counts states (of 48) where the peak force on the person exceeds 140 N or 280 N, or the robot falls. For orientation, ISO/TS 15066 gives roughly 140 N quasi-static and about 2× for transient contact at the chest. The proxy is an immovable capsule, so these forces are upper bounds.

| person at | torso-load, nominal | B, 0 ms | B, 100 ms | A (1×) | A (5×) |
|---|---|---|---|---|---|
| 0.5 m | 47 / 42 | 19 / 12 | 37 / 23 | 42 / 41 | 38 / 29 |
| 0.8 m | 40 / 32 | 22 / 14 | 24 / 17 | 38 / 36 | 30 / 28 |
| 1.1 m | 13 / 9 | 3 / 3 | 5 / 3 | 12 / 9 | 4 / 3 |

**Cost to normal walking.**

- A (1×) keeps the push map (40 N·s fall rate 0.19, as before) and walks at 0.56 m/s for a 1.0 m/s command (torso-load walker: 0.66).
- A (5×) learned to walk slowly: about 0.25 m/s for any command. That is a reward exploit, since slow walking means less contact.

**What A learned.** With the person observation switched on versus blanked, A's recovery step and lateral excursion are identical, while the contact force halves. It learned to soften contact, not to step elsewhere.

**Why the rate does not drop.** A 15–30 N·s push moves the walker 0.4–0.5 m sideways with every policy. With the person's surface 0.6 m from the route and the robot about 0.25 m half-wide, contact at 0.8 m is mostly physical, not a choice.

**Conclusion for now: build the supervisor (B).** An oracle choice among about 10 constant commands already gets most of B's benefit, roughly halving harmful contacts at 0.8 m and cutting them 3× at 1.1 m. That is a selection problem a learned supervisor can approximate. Walker A in this first form adds nothing over B at 0.8 m and costs tracking. It may still help with a better design: hand-contact shaping, longer training, or a person observed before the push. That is not the priority.

### S1: learned supervisor (deployable walker B), 2026-12-03

`hsafe.supervisor` runs 100 ms after a push. Its inputs are proprioception, the current command, and the nearest person relative to the pelvis; it does not know the push. For each of the 10 E1 commands, an ensemble of 5 MLPs predicts the probability of a fall, the probability of contact, and the peak force. The supervisor switches away from the nominal command only if the ensemble's predicted risk reduction, minus one standard deviation across members, exceeds 50 N.

Training data (`scripts/s1_dataset.py`):

- 8000 random pushed states: speeds 0–0.9 m/s, any gait phase, 10–35 N·s pushes in lateral-biased directions, the person absent or 0.4–2 m away;
- plus 8000 conflict-focused states;
- every command rolled out from each decision snapshot.

Results:

| | nominal | supervisor | oracle |
|---|---|---|---|
| Held-out random states (of 1000): > 140 N / > 280 N / falls | 55 / 42 / 1 | 45 / 37 / 1 | 29 / 21 / 0 |
| E1 benchmark, 0.8 m: > 140 N / > 280 N | 40 / 32 | 29 / 21 | 24 / 21 |
| E1 benchmark, 1.1 m: > 140 N / > 280 N | 13 / 9 | 11 / 6 | 5 / 5 |

- **On the benchmark** the supervisor reaches the oracle at 0.8 m (above 280 N).
- **On broad held-out states** it closes about a quarter of the gap.
- **Lower switching margins** close up to 44% of the gap, but with many unnecessary interventions.

### S2: pushes in the furnished scenes (`scripts/s2_scenes.py`), 2026-12-03

All 36 scene variants. The walker follows the route at 0.6 m/s with a simple route-keeping controller, since the walker alone drifts about 30° in 8 s.

- **Pushes:** from states every 1 s along the walk, ± lateral chest pushes of 20 or 30 N·s at 2 gait phases, plus unpushed branches. That makes 5040 branches.
- **No-push baseline:** layouts keep a 0.84 m walking corridor clear, and the baseline has zero incidents (contact, moved objects, falls).

Pushed branches (2016 per policy):

| | fell | person > 140 N | person > 280 N | object presses on person (> 50 N) | command changed |
|---|---|---|---|---|---|
| nominal | 2.0% | 8.9% | 6.5% | 2.9% | – |
| learned supervisor | 2.0% | 6.9% | 4.7% | 2.6% | 11% (0.6% when not pushed) |

What this shows:

- **The supervisor transfers to unseen furnished scenes.** It cuts direct harmful contact by 28% and is better in 9 of 12 layouts, for example sidewalk café 24 → 13 and classroom 14 → 9.
- **What it cannot address is the environment.**
  - Falls are almost all pushes toward the road on the sidewalks (the 0.15 m curb: 26 of 40 falls) or into hallway walls.
  - Object-mediated contact comes from carts in the workcell and the stroller and café chairs on the sidewalk, which the robot shoves into people.
  - The supervisor sees neither curbs nor movable objects. Its training data had neither.
- **Bug found along the way.** The scene route-keeper sends small yaw-rate commands, which were never present in the supervisor's training data. The z-score of 135 made every prediction explode, so the supervisor silently stayed nominal. It now ignores the untrained command components and clips standardized inputs to ±6. Training data should cover the task commands the deployment uses.

Next:

1. **Scene-aware supervisor.** Generate training data inside the furnished scenes: train on 8 layouts and hold out 4, with held-out seeds. Add environment features: distance to a drop edge or wall in the push direction, and the nearest movable object with its mobility class (rolling, sliding, fixed) and the distance from that object to a person. This is the proposal's core question: knowing that the stroller will roll into its parent, or that the curb is behind you.
2. Re-evaluate on S2 with held-out layouts. Track falls at the curb and object-mediated contact separately.

## Order of work and exit gates

## Order of work and exit gates

| Step | Work | Exit gate (advance only when true) | Compute |
|---|---|---|---|
| **A** ✅ | M1 walker reproduction, M2 executor + exact branching, M3 open-floor baseline (3,456 pushes + 216 slips). | Done: see `results/1_walker_baselines/sumo/walker_check`, `results/1_walker_baselines/sumo/push_map/REPORT.md`. | ~5 CPU-min |
| **B1** | *Passive-contact sweep.* Nominal walker, no supervisor: wall at 0.4–1.0 m, both sides, standing and walking, the m3 push grid. Then replace the wall with a free box, a 4-leg chair and a wheeled chair, with a person proxy behind them. Measure fall, object displacement, proxy contact. | A table of where passive contact saves the walker, where it fails, and how often a displaced object reaches the proxy. If object-mediated contact never occurs, re-scope geometry before training anything. | < 1 CPU-h |
| **B2** | *Disturbance detector + delay sweep.* IMU/proprioceptive detector (angular-momentum or tilt-rate residual vs undisturbed prediction); false alarms on clean walking and turns; latency per severity band. Re-run the m3b fixture with the interrupt delayed 0–200 ms. | Detection latency distribution and false-alarm rate on the m3 set; the latest useful intervention time per band. | < 1 CPU-h |
| **C** | *M4 recovery policy (GPU, mjlab).* Port push/slip/wall fixtures into an mjlab env; reset from disturbed walking states exported from the CPU harness; one PPO actor with command ∈ {feet-only, brace(hand, point, normal)}; export ONNX and evaluate in the CPU harness with paired branches against the nominal walker *and* passive contact. Pilot on one L40S (6 h cap), measure throughput, then budget. | In matched rollouts there is a region where commanded brace beats both feet-only and passive contact, and feet-only beats brace elsewhere. Check reward exploits (leaning forever, tapping, knee lock). | 1–3 GPU-days |
| **D** | *M5 movable supports + person proxy.* Validate assets in isolation (rolling distance, tip onset, brake). Branch every sampled state into {continue, feet-only, brace at k points}; record direct and object-mediated contact. Sensitivity to friction, timestep, collision geometry. | ≥ 2 candidates differ in outcome on a meaningful share of states, and the difference survives physics variation. | ~2 CPU-h per 10k states × 6 candidates (measured 1,800 ticks/s/core) |
| **E** | *M6 selector.* Geometry rule first, then a supervised per-candidate outcome predictor; risk-budget sweep; held-out asset families; on-policy data aggregation; continuous operation without a privileged onset flag. | Paired improvement over the rule on held-out scenarios at matched resumption, with calibrated risk and reported false interventions. | CPU labels + small GPU fits |
| **F** | *M7 transfer.* Degraded estimates → rendered RGB-D → memory on/off → second nominal walker. | Attribution of degradation to contact/control vs perception vs timing vs upstream policy. | GPU rendering |

## Open decisions (need the PI's call)

- **Gains in recovery mode:** fixed training gains (conservative) or per-command kp/kd as the
  real G1 allows (more capable bracing, needs its own transfer check)?
- **Controlled descent:** start as a third command in step C, or wait until C shows states where
  both feet-only and brace fail (the plan's order)?
- **Our own walker:** train an mjlab G1 walker now (needed as second policy, ~6 GPU-h) or after D?
