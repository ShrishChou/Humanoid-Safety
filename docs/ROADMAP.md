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

## Order of work and exit gates

| Step | Work | Exit gate (advance only when true) | Compute |
|---|---|---|---|
| **A** ✅ | M1 walker reproduction, M2 executor + exact branching, M3 open-floor baseline (3,456 pushes + 216 slips). | Done: see `results/m1`, `results/m3/REPORT.md`. | ~5 CPU-min |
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
