# S0 / S1: matched disturbances, persistent reachable objects, identical states

**Question.** From the *same* physics state and the *same* disturbance, how do the controllers we have compare? Specifically:

- When a person gets hit, could any tested action have avoided it?
- Does a model-based L0 filter help or hinder recovery?
- From that, which skill should we build first?

## Setup

All runs use the CPU MuJoCo harness, the G1 with Dex3 hands, and deterministic branching. Code: `src/hsafe/s0.py`, `scripts/s0_*.py`.

### States

1024 states, built as 16 layouts × 2 speeds × 4 gait phases × 8 disturbances.

- **Layouts (16).** Everything is on the robot's left and present from t = 0, placed alongside where the robot will be at push onset:
  - **support only:** wall, desk, box or caster chair at 0.45 or 0.7 m (8 layouts);
  - **person beside the path:** at 0.75 or 1.05 m lateral, 0 or 0.5 m ahead (4 layouts);
  - **person behind a box or chair** (4 layouts).
- **Speed:** standing, or walking at 0.4 m/s.
- **Gait phase:** onset at 2.0, 2.1, 2.2 or 2.3 s.
- **Disturbances (8):** a 20 or 35 N s shove (0.1 s), or a 60 or 120 N push for 2 s, from the left or back-left.
  - Applied at the torso's centre of mass, as in both walkers' training.
  - The first run applied them at the torso frame origin. That toppled C3 under back-left shoves that do not topple it in mjlab, so the run is superseded (`../s0_v1_push_at_torso_frame/`).

### Branching

The plain walker walks the route until 0.4 s before onset. That state is saved, and every controller continues from it under the same disturbance.

| controller | what it is |
|---|---|
| `walker` | Dex3 calm walker (dex3-calm-r3), task command. |
| `walker+<cmd>` | Same walker. One of the supervisor's 9 alternative commands is issued 100 ms after onset (stop, slow, lean into the push, go with the push, turn away, back off, tuck hands, hands toward the push, stop and tuck hands). |
| `supervisor` | The existing learned supervisor (`hsafe.supervisor`) choosing among those commands. It was trained over a different walker (g1fm-s1p, rubber hands). |
| `command_oracle` | The best of the 10 commands in hindsight: the ceiling for command-level selection. |
| `force_walker_K0/100/300` | C3, the compliance-trained walker. Ported to the CPU harness and checked against mjlab: max tilt 9–14° vs 9–15° on the same shoves. Uses the privileged true force; commanded stiffness K = 0 / 100 / 300 N/m. |
| `force_walker_K100_fullgain` | Diagnostic: C3 with its learned stiffness overridden to nominal. |

Each controller runs with the S1 filter off and on. There is also a "naive" filter variant in which the walker observes the filtered action.

### Outcomes

- **person > 140 N:** peak force on the person proxy, direct or through an object, above the ISO/TS 15066 quasi-static chest limit. The proxy is a stationary soft capsule.
- **fell:** pelvis tilt > 70°, pelvis below 0.45 m, or a non-foot body on the ground.
- **damage:** more than 400 N on the pelvis or torso, or the torso hitting the ground at more than 150 N.
- **recovered:** back inside the undisturbed envelope for that speed for 0.5 s after the disturbance ends.
- **arm speed toward the person:** elbow and hand approach speed within 0.5 m of them.

### S1 filter (L0, no learning)

- Joint-range clamp.
- Arm target rate limit of 8 rad/s (undisturbed walking peaks at 5 rad/s).
- Elbow and hand approach-speed cap near a person: 0.25 m/s at 0.1 m, rising to 1.5 m/s at 0.6 m.
- Legs are never limited.
- For C3 it acts on the effective motor target q + s(q* − q).

### Robustness

A full replicate with every onset 10 ms later:

- **Per-state classes:** 92.6% of person states keep the same avoidability class.
- **Aggregate rates move by at most 2 percentage points:** avoidable 26.0% vs 24.8%, unavoidable 2.3% vs 2.0%.

## Results

![outcomes](figures/outcomes_by_controller.png)

Filter off, 1024 states (person columns over the 512 person states):

| controller | person > 140 N | fell | damage | recovered | arm speed toward person |
|---|---|---|---|---|---|
| plain walker | 35% | 24% | 11% | 59% | 0.85 m/s |
| supervisor | 34% | 24% | 11% | 59% | 0.85 m/s |
| supervisor, no switching margin | 35% | 25% | 11% | 59% | 0.91 m/s |
| best of 10 commands (hindsight) | 21% | 19% | 6% | 60% | 0.79 m/s |
| plain walker + S1 | 36% | 32% | 11% | 52% | 0.79 m/s |
| force walker C3, K = 100 | **8%** | **14%** | **3%** | **75%** | 0.31 m/s |
| C3 with nominal gains | 17% | 71% | 4% | 7% | 0.71 m/s |

### 1. Most harmful contact was avoidable, but not by the controllers we deploy

![avoidability](figures/avoidability_by_disturbance.png)

Over the 512 person states:

| class | share | meaning |
|---|---|---|
| no conflict | 65% | the plain walker stays below 140 N |
| **avoidable** | **26%** | the walker hits, but some tested action stays below 140 N without falling or damage |
| avoidable only by falling | 6% | |
| unavoidable | 2.3% | no tested action stayed below 140 N |

The last two classes come almost entirely from the 120 N push and the 35 N s shove.

Which controllers found the avoidable states:

- **force walker:** 91% (filter off, any K);
- **best of 10 commands in hindsight:** 46%;
- **the deployed supervisor:** 3%. It kept the nominal command in 1021 of 1024 states; removing its switching margin does not help.
- Only 4.5% of avoidable states were missed by every deployable controller.

### 2. What hits the person is legs and shoved objects, while the robot is upright

Anatomy of the plain walker's 177 harmful contacts (`../s0_extra`):

| person position | what carried the peak force |
|---|---|
| beside the path | legs 69%, arms and hands 21%, torso and pelvis 10% |
| behind a box or chair | the shoved object 92% |

80% of harmful contacts happen *before* any fall begins: the robot's own recovery steps and shoves cause them.

### 3. Command switching has a low ceiling

- **Hindsight ceiling:** even picking the best command per state leaves 21% harmful contact (vs 35%).
- **Stopping doesn't help:** "stop" while walking leaves person hits at 43%, the same as continuing.

This repeats the earlier stage-2 result (commands soften contact but rarely avoid it) in a harder benchmark.

### 4. Soft whole-body absorption is the large lever, but C3 is not a usable walker

- **The benefit holds without walking:** standing still, C3 roughly halves person hits and cuts damage by two-thirds against the plain walker (11% vs 26% hits, 4% vs 13% damage). So the benefit is not just "it stops walking".
- **It moves less:** median excursion 0.53 m vs 0.76 m. In the videos it drops into a low, bent-knee stance and absorbs the push instead of stepping into the person.
- **It stays off supports:** desk impacts on pelvis or torso fall from 43% to 7%, box overload from 64% to 26%. It touches supports less, absorbing in place rather than bracing.
- **But it cannot do the task.** C1, C2b and C3 all pin every limb's stiffness at the 0.3 floor and stand roughly still under a 0.4 m/s command, in mjlab as well as here. With nominal gains its joint policy falls in 71% of states.

### 5. S1 hindered recovery and did not reduce harm

![filter](figures/filter_paired.png)

Paired over the same 1024 states, the plain walker with S1:

- **falls:** worse in 95 states, better in 12 (p ≈ 2e-12); 24% → 32%;
- **person > 140 N:** worse in 24, better in 15 (p = 0.2);
- **recovered:** 59% → 52%;
- **arm approach speed:** 0.85 → 0.79 m/s.

The ablation (`../s0_extra`) shows both components hurt on their own:

| component alone | falls worse / better |
|---|---|
| arm rate limit | 85 / 9 |
| person-proximity cap | 91 / 13 |

Neither changes harm. The walker uses its arms to balance, and arms cause only about 10% of harmful contacts.

Two more findings:

- **For C3 the filter is close to neutral:** falls better in 27 states and worse in 19; harm worse in 16 and better in 6 (p = 0.05).
- **Letting the walker see the filtered action is worse still:** harm worse in 55 states and better in 23 (p = 4e-4). A filter in a safety layer must not feed its edits back into an untrained policy's inputs.

## First new skill: a gated compliant-absorb reflex (L1)

| result | implication |
|---|---|
| Most harmful contact is avoidable (26%) and happens while upright (80%), by legs and shoved objects | The fix is in how the body absorbs a disturbance, not in arm limits (S1 hindered) or command choice (21% ceiling, 3% found). |
| Soft whole-body absorption avoided 91% of the avoidable cases and cut falls and damage | It is the right behavior during a disturbance. |
| C3 learned it as a permanent state and lost locomotion | It must be bounded in time. |

The skill:

- **Trigger:** the Phase 1 fused disturbance detector (detects a shove in about 40 ms, a sustained push in about 220 ms).
- **Takeover:** while the detector fires, a reflex policy takes over from the task walker. It has learned per-limb impedance, keeps its feet planted or uses short steps away from people and objects, and keeps away from load it cannot pass to a support.
- **Handback:** it hands back to the walker once stable.
- **Training:** as its own policy, from states produced by the task walker (exactly S0's branching). Rewards:
  - person force and object-into-person force;
  - damage and falls;
  - jerk;
  - reaching a hand-back-ready stance (nominal gains, upright, low velocity) within a bounded time, so the soft state can't become permanent.
- **Pass criteria on S0** (same states, the reflex replacing the force walker):
  - person > 140 N at or below C3's 8%;
  - falls at or below 14%;
  - hand-back to the plain walker in at least 90% of non-fall cases;
  - the walker's task speed restored afterwards.

**Second skill: safe descent (L3).** It covers the "avoidable only by falling" and unavoidable states (8% of person states, mostly the 120 N push). It is also the natural place to add bracing, since no controller here braces on supports yet.

**What we are not building first:**
- arm-only limits;
- a better command supervisor: its ceiling is low here, and it needs retraining for this walker before it can be judged fairly.

## Caveats

- **Single policies, single seed; deterministic simulation.** The 10 ms replicate bounds per-state chaos (92.6% agreement).
- **"Unavoidable" means only that no *tested* action avoided it.** The tested set is 10 commands, 3 stiffness settings, 2 walkers and the filter.
- **C3 uses the privileged true force.** C4 (estimated force) is untrained. The reflex must be trained on the Phase 1 estimate.
- **The supervisor runs over a walker it was not trained for,** so its near-total inaction partly reflects that mismatch.
- **The person proxy is stationary.** People who move are a later S0 extension.

## Files

- `summary.json` / `summary.md`: per-controller tables (filter off and on, by family), avoidability, paired filter statistics.
- `per_state.json`: class, best action and successful actions for every person state.
- `cases.json`: the filmed cases.
- `followup.json`: anatomy, S1 ablation, replicate agreement.
- `figures/`: the three figures above.
- `videos/` (not in git): 14 side-by-side clips from identical states, each panel labelled with controller, person force and fall. Each replay is checked against the benchmark row; all match exactly.
  - `00`–`02`: avoidable, missed by every deployable controller;
  - `03`, `04`: avoidable, found;
  - `05`–`07`: unavoidable;
  - `08`, `09`: S1 helped;
  - `10`, `11`: S1 hindered;
  - `12`, `13`: falls in box layouts.
