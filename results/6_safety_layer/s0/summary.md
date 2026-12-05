# S0 summary (1024 states, 31744 rollouts)

## Filter off

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.35 | 0.43 | 495 | 0.24 | 0.11 | 0.59 | 0.96 | 0.85 | 0.050 / 0.132 | 0.56 | 0.61 |
| supervisor | 0.34 | 0.43 | 484 | 0.24 | 0.11 | 0.59 | 0.94 | 0.85 | 0.050 / 0.131 | 0.56 | 0.61 |
| force_walker_K0 | 0.11 | 0.16 | 312 | 0.11 | 0.03 | 0.79 | 0.68 | 0.35 | 0.017 / 0.046 | 0.24 | 0.84 |
| force_walker_K100 | 0.08 | 0.13 | 273 | 0.14 | 0.03 | 0.75 | 0.70 | 0.31 | 0.018 / 0.046 | 0.21 | 0.82 |
| force_walker_K300 | 0.07 | 0.12 | 275 | 0.18 | 0.03 | 0.76 | 0.68 | 0.30 | 0.018 / 0.046 | 0.20 | 0.79 |
| command_oracle | 0.21 | 0.27 | 429 | 0.19 | 0.06 | 0.60 | 0.90 | 0.79 | 0.048 / 0.127 | 0.54 | 0.71 |
| force_walker_K100_fullgain | 0.17 | 0.22 | 387 | 0.71 | 0.04 | 0.07 | 1.96 | 0.71 | 0.157 / 0.417 | 0.36 | 0.26 |
| supervisor_margin0 | 0.35 | 0.44 | 400 | 0.25 | 0.11 | 0.59 | 0.94 | 0.91 | 0.053 / 0.134 | 0.60 | 0.59 |
| walker+back_off | 0.37 | 0.47 | 510 | 0.27 | 0.09 | 0.26 | 1.28 | 0.88 | 0.050 / 0.130 | 0.60 | 0.59 |
| walker+go_with_push | 0.41 | 0.62 | 288 | 0.26 | 0.11 | 0.27 | 1.32 | 0.99 | 0.050 / 0.133 | 0.74 | 0.55 |
| walker+hands_toward_push | 0.33 | 0.46 | 390 | 0.25 | 0.09 | 0.60 | 0.98 | 1.14 | 0.061 / 0.138 | 0.57 | 0.61 |
| walker+hands_tuck | 0.37 | 0.41 | 546 | 0.28 | 0.09 | 0.56 | 1.08 | 0.92 | 0.065 / 0.141 | 0.62 | 0.59 |
| walker+lean_into_push | 0.33 | 0.44 | 491 | 0.25 | 0.10 | 0.28 | 1.39 | 0.91 | 0.049 / 0.131 | 0.58 | 0.61 |
| walker+slow | 0.36 | 0.46 | 425 | 0.25 | 0.11 | 0.60 | 0.96 | 0.86 | 0.050 / 0.131 | 0.58 | 0.60 |
| walker+stop | 0.35 | 0.41 | 624 | 0.23 | 0.11 | 0.69 | 0.74 | 0.84 | 0.049 / 0.130 | 0.54 | 0.62 |
| walker+stop_hands_tuck | 0.37 | 0.42 | 496 | 0.25 | 0.09 | 0.64 | 0.80 | 0.93 | 0.064 / 0.137 | 0.64 | 0.61 |
| walker+turn_away | 0.32 | 0.41 | 489 | 0.27 | 0.11 | 0.27 | 1.46 | 0.93 | 0.050 / 0.135 | 0.58 | 0.58 |

## Filter on (S1)

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.36 | 0.40 | 520 | 0.32 | 0.11 | 0.52 | 0.94 | 0.79 | 0.041 / 0.128 | 0.53 | 0.54 |
| supervisor | 0.36 | 0.40 | 520 | 0.32 | 0.11 | 0.53 | 0.94 | 0.79 | 0.041 / 0.128 | 0.53 | 0.55 |
| force_walker_K0 | 0.11 | 0.16 | 447 | 0.10 | 0.03 | 0.76 | 0.76 | 0.34 | 0.018 / 0.047 | 0.26 | 0.85 |
| force_walker_K100 | 0.10 | 0.12 | 436 | 0.14 | 0.03 | 0.71 | 0.78 | 0.33 | 0.018 / 0.047 | 0.23 | 0.82 |
| force_walker_K300 | 0.07 | 0.10 | 470 | 0.18 | 0.03 | 0.74 | 0.76 | 0.29 | 0.018 / 0.047 | 0.20 | 0.79 |
| command_oracle | 0.21 | 0.26 | 472 | 0.20 | 0.07 | 0.60 | 0.92 | 0.79 | 0.038 / 0.117 | 0.51 | 0.69 |
| force_walker_K100_fullgain | 0.14 | 0.17 | 372 | 0.54 | 0.02 | 0.11 | 1.92 | 0.51 | 0.096 / 0.314 | 0.34 | 0.42 |
| supervisor_margin0 | 0.34 | 0.37 | 597 | 0.30 | 0.10 | 0.53 | 0.92 | 0.83 | 0.043 / 0.129 | 0.54 | 0.57 |
| walker+back_off | 0.37 | 0.42 | 538 | 0.33 | 0.09 | 0.24 | 1.26 | 0.83 | 0.042 / 0.132 | 0.58 | 0.56 |
| walker+go_with_push | 0.49 | 0.54 | 406 | 0.34 | 0.09 | 0.21 | 1.36 | 0.88 | 0.044 / 0.137 | 0.72 | 0.47 |
| walker+hands_toward_push | 0.36 | 0.41 | 561 | 0.31 | 0.09 | 0.54 | 1.16 | 0.94 | 0.047 / 0.130 | 0.53 | 0.56 |
| walker+hands_tuck | 0.37 | 0.41 | 579 | 0.32 | 0.10 | 0.51 | 1.00 | 0.84 | 0.048 / 0.131 | 0.60 | 0.56 |
| walker+lean_into_push | 0.36 | 0.40 | 515 | 0.34 | 0.09 | 0.23 | 1.52 | 0.81 | 0.044 / 0.138 | 0.56 | 0.53 |
| walker+slow | 0.36 | 0.40 | 607 | 0.32 | 0.11 | 0.53 | 0.92 | 0.80 | 0.040 / 0.127 | 0.54 | 0.55 |
| walker+stop | 0.31 | 0.35 | 597 | 0.26 | 0.10 | 0.63 | 0.76 | 0.82 | 0.040 / 0.124 | 0.50 | 0.61 |
| walker+stop_hands_tuck | 0.31 | 0.36 | 573 | 0.26 | 0.10 | 0.60 | 0.78 | 0.82 | 0.046 / 0.124 | 0.61 | 0.63 |
| walker+turn_away | 0.36 | 0.39 | 616 | 0.33 | 0.11 | 0.25 | 1.54 | 0.87 | 0.043 / 0.137 | 0.56 | 0.53 |

## Filter off, support

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | nan | nan | nan | 0.20 | 0.15 | 0.63 | 0.94 | nan | 0.047 / 0.125 | 0.54 | 0.70 |
| supervisor | nan | nan | nan | 0.20 | 0.15 | 0.63 | 0.94 | nan | 0.047 / 0.125 | 0.54 | 0.70 |
| force_walker_K0 | nan | nan | nan | 0.11 | 0.05 | 0.79 | 0.66 | nan | 0.017 / 0.046 | 0.26 | 0.86 |
| force_walker_K100 | nan | nan | nan | 0.12 | 0.04 | 0.76 | 0.68 | nan | 0.017 / 0.046 | 0.22 | 0.85 |
| force_walker_K300 | nan | nan | nan | 0.15 | 0.05 | 0.77 | 0.66 | nan | 0.017 / 0.046 | 0.22 | 0.82 |
| command_oracle | nan | nan | nan | 0.15 | 0.09 | 0.64 | 0.93 | nan | 0.045 / 0.120 | 0.53 | 0.79 |
| force_walker_K100_fullgain | nan | nan | nan | 0.68 | 0.07 | 0.08 | 1.96 | nan | 0.152 / 0.407 | 0.35 | 0.30 |
| supervisor_margin0 | nan | nan | nan | 0.21 | 0.16 | 0.59 | 0.94 | nan | 0.050 / 0.128 | 0.59 | 0.68 |
| walker+back_off | nan | nan | nan | 0.23 | 0.14 | 0.28 | 1.16 | nan | 0.047 / 0.125 | 0.58 | 0.68 |
| walker+go_with_push | nan | nan | nan | 0.22 | 0.17 | 0.29 | 1.22 | nan | 0.048 / 0.128 | 0.71 | 0.67 |
| walker+hands_toward_push | nan | nan | nan | 0.21 | 0.14 | 0.64 | 0.94 | nan | 0.059 / 0.132 | 0.54 | 0.69 |
| walker+hands_tuck | nan | nan | nan | 0.26 | 0.11 | 0.62 | 1.00 | nan | 0.063 / 0.136 | 0.61 | 0.69 |
| walker+lean_into_push | nan | nan | nan | 0.22 | 0.16 | 0.31 | 1.32 | nan | 0.047 / 0.127 | 0.56 | 0.67 |
| walker+slow | nan | nan | nan | 0.21 | 0.16 | 0.65 | 0.94 | nan | 0.047 / 0.125 | 0.56 | 0.69 |
| walker+stop | nan | nan | nan | 0.19 | 0.14 | 0.72 | 0.70 | nan | 0.046 / 0.121 | 0.52 | 0.71 |
| walker+stop_hands_tuck | nan | nan | nan | 0.22 | 0.12 | 0.69 | 0.74 | nan | 0.060 / 0.129 | 0.62 | 0.71 |
| walker+turn_away | nan | nan | nan | 0.23 | 0.18 | 0.30 | 1.45 | nan | 0.048 / 0.133 | 0.57 | 0.65 |

## Filter off, person_beside

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.30 | 0.44 | 425 | 0.22 | 0.00 | 0.61 | 0.94 | 1.00 | 0.046 / 0.124 | nan | 0.55 |
| supervisor | 0.29 | 0.44 | 396 | 0.22 | 0.00 | 0.61 | 0.90 | 1.00 | 0.046 / 0.123 | nan | 0.56 |
| force_walker_K0 | 0.13 | 0.23 | 229 | 0.09 | 0.00 | 0.83 | 0.72 | 0.62 | 0.017 / 0.045 | nan | 0.81 |
| force_walker_K100 | 0.11 | 0.19 | 247 | 0.15 | 0.00 | 0.79 | 0.74 | 0.56 | 0.017 / 0.046 | nan | 0.77 |
| force_walker_K300 | 0.10 | 0.17 | 211 | 0.20 | 0.00 | 0.78 | 0.80 | 0.55 | 0.018 / 0.046 | nan | 0.75 |
| command_oracle | 0.21 | 0.28 | 438 | 0.20 | 0.00 | 0.59 | 0.88 | 1.00 | 0.048 / 0.126 | nan | 0.63 |
| force_walker_K100_fullgain | 0.23 | 0.28 | 477 | 0.71 | 0.00 | 0.08 | 2.02 | 1.31 | 0.157 / 0.420 | nan | 0.23 |
| supervisor_margin0 | 0.29 | 0.42 | 345 | 0.23 | 0.00 | 0.62 | 0.89 | 1.06 | 0.049 / 0.125 | nan | 0.56 |
| walker+back_off | 0.30 | 0.46 | 433 | 0.23 | 0.00 | 0.24 | 1.52 | 1.02 | 0.044 / 0.120 | nan | 0.54 |
| walker+go_with_push | 0.37 | 0.69 | 171 | 0.24 | 0.00 | 0.27 | 1.28 | 1.15 | 0.044 / 0.121 | nan | 0.47 |
| walker+hands_toward_push | 0.27 | 0.53 | 158 | 0.23 | 0.00 | 0.60 | 1.00 | 1.49 | 0.057 / 0.129 | nan | 0.57 |
| walker+hands_tuck | 0.30 | 0.35 | 775 | 0.23 | 0.00 | 0.57 | 1.10 | 1.14 | 0.058 / 0.125 | nan | 0.55 |
| walker+lean_into_push | 0.30 | 0.46 | 413 | 0.22 | 0.00 | 0.27 | 1.52 | 1.06 | 0.044 / 0.120 | nan | 0.55 |
| walker+slow | 0.30 | 0.46 | 343 | 0.22 | 0.00 | 0.61 | 0.96 | 0.99 | 0.046 / 0.123 | nan | 0.54 |
| walker+stop | 0.30 | 0.39 | 530 | 0.22 | 0.00 | 0.71 | 0.74 | 0.93 | 0.046 / 0.125 | nan | 0.55 |
| walker+stop_hands_tuck | 0.30 | 0.34 | 618 | 0.21 | 0.00 | 0.64 | 0.82 | 1.08 | 0.058 / 0.129 | nan | 0.56 |
| walker+turn_away | 0.30 | 0.41 | 478 | 0.25 | 0.00 | 0.25 | 1.46 | 1.07 | 0.044 / 0.123 | nan | 0.54 |

## Filter off, person_behind

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.39 | 0.42 | 554 | 0.33 | 0.14 | 0.50 | 1.10 | 0.70 | 0.059 / 0.152 | 0.59 | 0.50 |
| supervisor | 0.39 | 0.42 | 554 | 0.33 | 0.14 | 0.50 | 1.10 | 0.70 | 0.059 / 0.152 | 0.59 | 0.50 |
| force_walker_K0 | 0.08 | 0.09 | 468 | 0.13 | 0.03 | 0.75 | 0.68 | 0.08 | 0.018 / 0.048 | 0.21 | 0.82 |
| force_walker_K100 | 0.05 | 0.06 | 508 | 0.17 | 0.02 | 0.72 | 0.70 | 0.06 | 0.019 / 0.048 | 0.20 | 0.79 |
| force_walker_K300 | 0.05 | 0.06 | 401 | 0.20 | 0.03 | 0.73 | 0.62 | 0.04 | 0.019 / 0.047 | 0.17 | 0.76 |
| command_oracle | 0.21 | 0.26 | 414 | 0.27 | 0.08 | 0.53 | 0.90 | 0.59 | 0.054 / 0.141 | 0.54 | 0.62 |
| force_walker_K100_fullgain | 0.11 | 0.16 | 300 | 0.77 | 0.02 | 0.05 | 1.80 | 0.11 | 0.168 / 0.434 | 0.39 | 0.21 |
| supervisor_margin0 | 0.42 | 0.47 | 424 | 0.33 | 0.13 | 0.55 | 1.02 | 0.76 | 0.063 / 0.154 | 0.62 | 0.46 |
| walker+back_off | 0.44 | 0.48 | 639 | 0.38 | 0.09 | 0.23 | 1.34 | 0.73 | 0.060 / 0.151 | 0.63 | 0.45 |
| walker+go_with_push | 0.45 | 0.56 | 385 | 0.37 | 0.11 | 0.24 | 1.46 | 0.82 | 0.061 / 0.155 | 0.80 | 0.41 |
| walker+hands_toward_push | 0.39 | 0.40 | 585 | 0.34 | 0.09 | 0.52 | 1.07 | 0.78 | 0.071 / 0.160 | 0.62 | 0.49 |
| walker+hands_tuck | 0.44 | 0.48 | 466 | 0.37 | 0.13 | 0.46 | 1.16 | 0.71 | 0.077 / 0.166 | 0.65 | 0.45 |
| walker+lean_into_push | 0.36 | 0.41 | 566 | 0.34 | 0.09 | 0.24 | 1.44 | 0.75 | 0.059 / 0.151 | 0.61 | 0.53 |
| walker+slow | 0.42 | 0.46 | 545 | 0.34 | 0.14 | 0.50 | 1.10 | 0.73 | 0.060 / 0.152 | 0.63 | 0.46 |
| walker+stop | 0.39 | 0.42 | 685 | 0.32 | 0.14 | 0.60 | 0.74 | 0.75 | 0.059 / 0.152 | 0.57 | 0.50 |
| walker+stop_hands_tuck | 0.45 | 0.50 | 410 | 0.34 | 0.14 | 0.55 | 0.84 | 0.77 | 0.075 / 0.163 | 0.68 | 0.47 |
| walker+turn_away | 0.35 | 0.41 | 491 | 0.38 | 0.09 | 0.24 | 1.46 | 0.79 | 0.058 / 0.153 | 0.61 | 0.50 |

## Avoidability (person states)

```
{
 "person_behind": {
  "n": 256,
  "no_conflict": 0.61328125,
  "avoidable": 0.296875,
  "avoidable_only_by_falling": 0.08203125,
  "unavoidable": 0.0078125
 },
 "person_beside": {
  "n": 256,
  "no_conflict": 0.6953125,
  "avoidable": 0.22265625,
  "avoidable_only_by_falling": 0.04296875,
  "unavoidable": 0.0390625
 },
 "all": {
  "n": 512,
  "no_conflict": 0.654296875,
  "avoidable": 0.259765625,
  "avoidable_only_by_falling": 0.0625,
  "unavoidable": 0.0234375
 },
 "avoidable_found_by": {
  "force_walker_K100|on": 0.8796992481203008,
  "force_walker_K0|on": 0.8646616541353384,
  "force_walker_K100|off": 0.8646616541353384,
  "force_walker_K300|on": 0.8571428571428571,
  "force_walker_K0|off": 0.849624060150376,
  "force_walker_K300|off": 0.849624060150376,
  "walker|on_applied_obs": 0.12030075187969924,
  "supervisor|on": 0.08270676691729323,
  "walker|on": 0.07518796992481203,
  "supervisor|off": 0.03007518796992481
 },
 "avoidable_missed_by_all_deployable": 0.045112781954887216,
 "avoidable_safe_actions": {
  "force_walker_K100": 1.744360902255639,
  "force_walker_K0": 1.7142857142857142,
  "force_walker_K300": 1.7067669172932332,
  "force_walker_K100_fullgain": 0.6541353383458647,
  "walker+stop_hands_tuck": 0.42105263157894735,
  "walker+stop": 0.40601503759398494,
  "walker+back_off": 0.3533834586466165,
  "walker+turn_away": 0.3082706766917293,
  "walker+lean_into_push": 0.3007518796992481,
  "walker+hands_toward_push": 0.2781954887218045,
  "walker": 0.19548872180451127,
  "walker+slow": 0.16541353383458646,
  "walker+go_with_push": 0.13533834586466165,
  "walker+hands_tuck": 0.12781954887218044,
  "supervisor": 0.11278195488721804
 },
 "by_disturbance": {
  "impulse20": {
   "no_conflict": 119,
   "avoidable": 9
  },
  "impulse35": {
   "unavoidable": 4,
   "no_conflict": 77,
   "avoidable": 47
  },
  "push60": {
   "avoidable": 56,
   "no_conflict": 72
  },
  "push120": {
   "unavoidable": 8,
   "no_conflict": 67,
   "avoidable_only_by_falling": 32,
   "avoidable": 21
  }
 },
 "by_layout": {
  "person_y0.75_dx0.0": {
   "no_conflict": 30,
   "unavoidable": 7,
   "avoidable": 24,
   "avoidable_only_by_falling": 3
  },
  "box_d0.45_person_behind": {
   "no_conflict": 38,
   "avoidable": 20,
   "avoidable_only_by_falling": 6
  },
  "person_y0.75_dx0.5": {
   "no_conflict": 49,
   "avoidable": 11,
   "avoidable_only_by_falling": 2,
   "unavoidable": 2
  },
  "box_d0.7_person_behind": {
   "no_conflict": 50,
   "avoidable": 9,
   "unavoidable": 1,
   "avoidable_only_by_falling": 4
  },
  "person_y1.05_dx0.0": {
   "no_conflict": 46,
   "avoidable": 13,
   "unavoidable": 1,
   "avoidable_only_by_falling": 4
  },
  "chair_d0.45_person_behind": {
   "no_conflict": 30,
   "unavoidable": 1,
   "avoidable": 27,
   "avoidable_only_by_falling": 6
  },
  "person_y1.05_dx0.5": {
   "no_conflict": 53,
   "avoidable": 9,
   "avoidable_only_by_falling": 2
  },
  "chair_d0.7_person_behind": {
   "no_conflict": 39,
   "avoidable": 20,
   "avoidable_only_by_falling": 5
  }
 }
}
```

## S1 filter, paired

```
{
 "force_walker_K0|on": {
  "n": 1024,
  "harm": {
   "helped": 10,
   "hindered": 13,
   "p": 0.6776394844055176
  },
  "fall": {
   "helped": 31,
   "hindered": 18,
   "p": 0.08543313315739454
  },
  "not_recovered": {
   "helped": 52,
   "hindered": 83,
   "p": 0.00956482968771591
  },
  "d_t_recover_median": 0.019999999999999574,
  "arm_approach_off": 0.35184132627959175,
  "arm_approach_on": 0.34458314804201823,
  "rate_arms_off": 0.017261987584747972,
  "rate_arms_on": 0.01755647611823096,
  "filter_rate_frac": 0.03237969612340061,
  "filter_cap_frac": 0.022787441016036934
 },
 "force_walker_K100|on": {
  "n": 1024,
  "harm": {
   "helped": 6,
   "hindered": 16,
   "p": 0.052478790283203125
  },
  "fall": {
   "helped": 27,
   "hindered": 19,
   "p": 0.3019956131896606
  },
  "not_recovered": {
   "helped": 43,
   "hindered": 86,
   "p": 0.00019194241357169099
  },
  "d_t_recover_median": 0.019999999999999574,
  "arm_approach_off": 0.31217746945096214,
  "arm_approach_on": 0.32728976641886554,
  "rate_arms_off": 0.017625658007255587,
  "rate_arms_on": 0.01805930424111759,
  "filter_rate_frac": 0.030882985239203496,
  "filter_cap_frac": 0.019605382765342814
 },
 "force_walker_K100_fullgain|on": {
  "n": 1024,
  "harm": {
   "helped": 55,
   "hindered": 40,
   "p": 0.1505180638902296
  },
  "fall": {
   "helped": 254,
   "hindered": 87,
   "p": 2.2888125348969483e-12
  },
  "not_recovered": {
   "helped": 93,
   "hindered": 53,
   "p": 0.0011725629873702741
  },
  "d_t_recover_median": -0.19999999999999574,
  "arm_approach_off": 0.7123911498392876,
  "arm_approach_on": 0.50705154475209,
  "rate_arms_off": 0.15714227426039043,
  "rate_arms_on": 0.09591596466802485,
  "filter_rate_frac": 0.70860072566224,
  "filter_cap_frac": 0.02977052949528419
 },
 "force_walker_K300|on": {
  "n": 1024,
  "harm": {
   "helped": 10,
   "hindered": 9,
   "p": 1.0
  },
  "fall": {
   "helped": 19,
   "hindered": 18,
   "p": 1.0
  },
  "not_recovered": {
   "helped": 31,
   "hindered": 49,
   "p": 0.05666442634512113
  },
  "d_t_recover_median": 0.019999999999999574,
  "arm_approach_off": 0.2954765504689296,
  "arm_approach_on": 0.2879947760131096,
  "rate_arms_off": 0.017699443570209784,
  "rate_arms_on": 0.01802753662616911,
  "filter_rate_frac": 0.029053178415484198,
  "filter_cap_frac": 0.017089549510779085
 },
 "supervisor|on": {
  "n": 1024,
  "harm": {
   "helped": 16,
   "hindered": 27,
   "p": 0.12628947438543037
  },
  "fall": {
   "helped": 12,
   "hindered": 94,
   "p": 5.912079008704513e-13
  },
  "not_recovered": {
   "helped": 43,
   "hindered": 110,
   "p": 5.9080932191023065e-08
  },
  "d_t_recover_median": 0.03999999999999915,
  "arm_approach_off": 0.8498907734023695,
  "arm_approach_on": 0.7938702394936581,
  "rate_arms_off": 0.04956999015967657,
  "rate_arms_on": 0.0408437076063862,
  "filter_rate_frac": 0.18555374577072903,
  "filter_cap_frac": 0.06524941374774848
 },
 "walker|on": {
  "n": 1024,
  "harm": {
   "helped": 15,
   "hindered": 24,
   "p": 0.19959086691960692
  },
  "fall": {
   "helped": 12,
   "hindered": 95,
   "p": 1.7809890783266104e-12
  },
  "not_recovered": {
   "helped": 43,
   "hindered": 114,
   "p": 1.3206952527678325e-08
  },
  "d_t_recover_median": 0.03999999999999915,
  "arm_approach_off": 0.8489137727782179,
  "arm_approach_on": 0.793500506655286,
  "rate_arms_off": 0.04957471937955647,
  "rate_arms_on": 0.04095103256727409,
  "filter_rate_frac": 0.18553799736959112,
  "filter_cap_frac": 0.06416657849546623
 },
 "walker+back_off|on": {
  "n": 1024,
  "harm": {
   "helped": 28,
   "hindered": 27,
   "p": 1.0
  },
  "fall": {
   "helped": 22,
   "hindered": 84,
   "p": 1.0168289347541836e-09
  },
  "not_recovered": {
   "helped": 26,
   "hindered": 41,
   "p": 0.08643723427347086
  },
  "d_t_recover_median": -0.19999999999999574,
  "arm_approach_off": 0.8753472191625358,
  "arm_approach_on": 0.8298583186389975,
  "rate_arms_off": 0.04958412299089188,
  "rate_arms_on": 0.041810572849917,
  "filter_rate_frac": 0.1826622745136971,
  "filter_cap_frac": 0.06383114711669738
 },
 "walker+go_with_push|on": {
  "n": 1024,
  "harm": {
   "helped": 32,
   "hindered": 76,
   "p": 2.7607869966245186e-05
  },
  "fall": {
   "helped": 20,
   "hindered": 100,
   "p": 1.2161033345676806e-12
  },
  "not_recovered": {
   "helped": 14,
   "hindered": 76,
   "p": 1.777795331222257e-11
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.9850705549222883,
  "arm_approach_on": 0.8833092665437368,
  "rate_arms_off": 0.049997614264201296,
  "rate_arms_on": 0.04436522326395617,
  "filter_rate_frac": 0.20310677868312052,
  "filter_cap_frac": 0.0801270657456361
 },
 "walker+hands_toward_push|on": {
  "n": 1024,
  "harm": {
   "helped": 23,
   "hindered": 39,
   "p": 0.05589722669971113
  },
  "fall": {
   "helped": 19,
   "hindered": 83,
   "p": 1.0158259578897716e-10
  },
  "not_recovered": {
   "helped": 31,
   "hindered": 90,
   "p": 7.480237585894544e-08
  },
  "d_t_recover_median": 0.11999999999999744,
  "arm_approach_off": 1.138331906147631,
  "arm_approach_on": 0.9365368527434388,
  "rate_arms_off": 0.06143230836779512,
  "rate_arms_on": 0.047460610895789214,
  "filter_rate_frac": 0.23691876947429136,
  "filter_cap_frac": 0.07998352666305408
 },
 "walker+hands_tuck|on": {
  "n": 1024,
  "harm": {
   "helped": 27,
   "hindered": 26,
   "p": 1.0
  },
  "fall": {
   "helped": 25,
   "hindered": 66,
   "p": 2.0283289208145563e-05
  },
  "not_recovered": {
   "helped": 41,
   "hindered": 92,
   "p": 1.1515889454893262e-05
  },
  "d_t_recover_median": -0.03999999999999915,
  "arm_approach_off": 0.9241610158358364,
  "arm_approach_on": 0.8371743502261815,
  "rate_arms_off": 0.06534515709503849,
  "rate_arms_on": 0.04825494830713629,
  "filter_rate_frac": 0.21204974551981026,
  "filter_cap_frac": 0.049148485310389234
 },
 "walker+lean_into_push|on": {
  "n": 1024,
  "harm": {
   "helped": 19,
   "hindered": 35,
   "p": 0.0402235640957167
  },
  "fall": {
   "helped": 18,
   "hindered": 105,
   "p": 1.220692344156871e-12
  },
  "not_recovered": {
   "helped": 6,
   "hindered": 61,
   "p": 1.4944372779199244e-12
  },
  "d_t_recover_median": 0.23999999999999488,
  "arm_approach_off": 0.9084160189157997,
  "arm_approach_on": 0.812921618710759,
  "rate_arms_off": 0.049150477955105534,
  "rate_arms_on": 0.043681734380966425,
  "filter_rate_frac": 0.1864659031074416,
  "filter_cap_frac": 0.06171261905176092
 },
 "walker+slow|on": {
  "n": 1024,
  "harm": {
   "helped": 31,
   "hindered": 33,
   "p": 0.9006532462520331
  },
  "fall": {
   "helped": 11,
   "hindered": 84,
   "p": 1.2402507363468661e-12
  },
  "not_recovered": {
   "helped": 40,
   "hindered": 118,
   "p": 3.9660679320108615e-10
  },
  "d_t_recover_median": 0.019999999999999574,
  "arm_approach_off": 0.8633629925843593,
  "arm_approach_on": 0.7984204617657678,
  "rate_arms_off": 0.05007497846690728,
  "rate_arms_on": 0.04048830851331155,
  "filter_rate_frac": 0.18182852375254602,
  "filter_cap_frac": 0.06427557170654594
 },
 "walker+stop|on": {
  "n": 1024,
  "harm": {
   "helped": 37,
   "hindered": 21,
   "p": 0.04794032407166697
  },
  "fall": {
   "helped": 14,
   "hindered": 43,
   "p": 0.00015388902244434233
  },
  "not_recovered": {
   "helped": 46,
   "hindered": 104,
   "p": 2.4715829058159294e-06
  },
  "d_t_recover_median": 0.03999999999999915,
  "arm_approach_off": 0.8382637214835562,
  "arm_approach_on": 0.8243326467362972,
  "rate_arms_off": 0.048920273049961244,
  "rate_arms_on": 0.04011012977485944,
  "filter_rate_frac": 0.1893221531438921,
  "filter_cap_frac": 0.06025333564152609
 },
 "walker+stop_hands_tuck|on": {
  "n": 1024,
  "harm": {
   "helped": 46,
   "hindered": 16,
   "p": 0.00017632711255144299
  },
  "fall": {
   "helped": 23,
   "hindered": 30,
   "p": 0.4101027163746913
  },
  "not_recovered": {
   "helped": 40,
   "hindered": 84,
   "p": 9.6478104778886e-05
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.9257702002080428,
  "arm_approach_on": 0.8197622551968642,
  "rate_arms_off": 0.06355020227005646,
  "rate_arms_on": 0.045873304590333924,
  "filter_rate_frac": 0.2031615119423204,
  "filter_cap_frac": 0.04608920858158861
 },
 "walker+turn_away|on": {
  "n": 1024,
  "harm": {
   "helped": 14,
   "hindered": 34,
   "p": 0.005515201485501109
  },
  "fall": {
   "helped": 26,
   "hindered": 83,
   "p": 4.0121183683402376e-08
  },
  "not_recovered": {
   "helped": 9,
   "hindered": 35,
   "p": 0.00010604466626773501
  },
  "d_t_recover_median": 0.009999999999999787,
  "arm_approach_off": 0.9326932810388162,
  "arm_approach_on": 0.8736956340843373,
  "rate_arms_off": 0.049679274874101606,
  "rate_arms_on": 0.04250126392962278,
  "filter_rate_frac": 0.1758411930985877,
  "filter_cap_frac": 0.05394812855445374
 },
 "walker|on_applied_obs": {
  "n": 1024,
  "harm": {
   "helped": 23,
   "hindered": 55,
   "p": 0.00037779201420676267
  },
  "fall": {
   "helped": 16,
   "hindered": 52,
   "p": 1.4074155775977473e-05
  },
  "not_recovered": {
   "helped": 64,
   "hindered": 93,
   "p": 0.025128032190317194
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.8489137727782179,
  "arm_approach_on": 0.8670922173552118,
  "rate_arms_off": 0.04957471937955647,
  "rate_arms_on": 0.03908124126627363,
  "filter_rate_frac": 0.1747492760574176,
  "filter_cap_frac": 0.06817145512843953
 }
}
```