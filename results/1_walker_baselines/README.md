# 1. Walker baselines

**Question.** Which walker should the safety work build on? How does each one walk, and how often does it fall under pushes and slips?

**Experiments.** Each walker folder has two parts:

- `walker_check/`: 8 s walks at 0–1 m/s from 5 start phases. Measures speed tracking, heading drift, tilt and gait.
- `push_map/`: pushes at 0.6 m/s and standing, 8 directions × 2 heights × 5–60 N·s × 12 gait phases, plus slip patches. `REPORT.md` and figures.

| walker | what it is |
|---|---|
| sumo | External mjlab velocity walker; the first reference. `wall_contact/` holds the passive-wall test. |
| reach | G1-Force-Movement (FALCON port) first stage: walking plus hand reach. |
| torso_load | reach fine-tuned with sustained torso forces; the most push-robust. |
| person_aware, person_aware_w5 | Walker A: torso_load fine-tuned to avoid a person (see stage 2). |
| calm_r, calm_rf, calm_f, calm_r3 | Smoothness fine-tunes (see stage 4). calm_r3 is the chosen base. |

**Key numbers** (fall rate at a 40 N·s push while walking): sumo 0.56, reach 0.53, torso_load 0.19, calm_r3 0.24.

**Videos.** `<walker>/push_map/videos/` has 38 matched clips each for sumo, reach and torso_load: borderline pushes where the same push at a different gait phase falls or survives.
