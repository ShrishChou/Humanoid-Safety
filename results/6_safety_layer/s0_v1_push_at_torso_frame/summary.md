# S0 summary (1024 states, 31744 rollouts)

## Filter off

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.30 | 0.38 | 560 | 0.11 | 0.08 | 0.67 | 0.84 | 0.74 | 0.035 / 0.102 | 0.45 | 0.74 |
| supervisor | 0.30 | 0.38 | 558 | 0.11 | 0.08 | 0.67 | 0.84 | 0.74 | 0.035 / 0.102 | 0.45 | 0.74 |
| force_walker_K0 | 0.07 | 0.11 | 237 | 0.40 | 0.01 | 0.54 | 0.78 | 0.19 | 0.072 / 0.242 | 0.20 | 0.58 |
| force_walker_K100 | 0.07 | 0.09 | 339 | 0.43 | 0.01 | 0.49 | 0.80 | 0.17 | 0.074 / 0.248 | 0.19 | 0.56 |
| force_walker_K300 | 0.06 | 0.08 | 301 | 0.44 | 0.01 | 0.52 | 0.82 | 0.17 | 0.074 / 0.250 | 0.16 | 0.56 |
| command_oracle | 0.18 | 0.25 | 401 | 0.03 | 0.04 | 0.69 | 0.82 | 0.67 | 0.032 / 0.094 | 0.43 | 0.87 |
| force_walker_K100_fullgain | 0.09 | 0.11 | 287 | 0.85 | 0.01 | 0.01 | 1.96 | 0.46 | 0.160 / 0.434 | 0.23 | 0.14 |
| walker+back_off | 0.35 | 0.45 | 546 | 0.17 | 0.09 | 0.27 | 1.14 | 0.75 | 0.040 / 0.111 | 0.55 | 0.67 |
| walker+go_with_push | 0.43 | 0.63 | 299 | 0.16 | 0.10 | 0.30 | 1.02 | 0.92 | 0.042 / 0.118 | 0.71 | 0.62 |
| walker+hands_toward_push | 0.30 | 0.43 | 400 | 0.13 | 0.08 | 0.65 | 0.94 | 0.92 | 0.050 / 0.112 | 0.49 | 0.74 |
| walker+hands_tuck | 0.31 | 0.36 | 586 | 0.15 | 0.07 | 0.63 | 0.92 | 0.83 | 0.052 / 0.112 | 0.53 | 0.72 |
| walker+lean_into_push | 0.31 | 0.41 | 486 | 0.16 | 0.09 | 0.29 | 1.12 | 0.80 | 0.039 / 0.112 | 0.50 | 0.68 |
| walker+slow | 0.32 | 0.40 | 517 | 0.10 | 0.08 | 0.68 | 0.84 | 0.76 | 0.035 / 0.100 | 0.47 | 0.75 |
| walker+stop | 0.24 | 0.32 | 670 | 0.07 | 0.07 | 0.77 | 0.52 | 0.68 | 0.032 / 0.094 | 0.41 | 0.81 |
| walker+stop_hands_tuck | 0.28 | 0.33 | 547 | 0.11 | 0.08 | 0.72 | 0.48 | 0.76 | 0.050 / 0.106 | 0.50 | 0.77 |
| walker+turn_away | 0.29 | 0.40 | 487 | 0.18 | 0.10 | 0.30 | 1.28 | 0.81 | 0.040 / 0.117 | 0.49 | 0.67 |

## Filter on (S1)

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.35 | 0.36 | 695 | 0.20 | 0.08 | 0.63 | 0.82 | 0.71 | 0.034 / 0.108 | 0.44 | 0.67 |
| supervisor | 0.35 | 0.36 | 682 | 0.20 | 0.08 | 0.63 | 0.82 | 0.71 | 0.034 / 0.108 | 0.44 | 0.67 |
| force_walker_K0 | 0.04 | 0.04 | 596 | 1.00 | 0.01 | 0.00 | nan | 0.24 | 0.073 / 0.220 | 0.15 | 0.00 |
| force_walker_K100 | 0.04 | 0.04 | 539 | 1.00 | 0.00 | 0.00 | nan | 0.22 | 0.073 / 0.217 | 0.13 | 0.00 |
| force_walker_K300 | 0.04 | 0.04 | 529 | 1.00 | 0.00 | 0.00 | nan | 0.21 | 0.073 / 0.214 | 0.11 | 0.00 |
| command_oracle | 0.20 | 0.23 | 543 | 0.06 | 0.05 | 0.69 | 0.78 | 0.64 | 0.032 / 0.098 | 0.43 | 0.83 |
| force_walker_K100_fullgain | 0.12 | 0.13 | 297 | 0.87 | 0.01 | 0.01 | 2.16 | 0.33 | 0.104 / 0.367 | 0.28 | 0.12 |
| walker+back_off | 0.39 | 0.44 | 587 | 0.18 | 0.10 | 0.29 | 0.92 | 0.82 | 0.036 / 0.116 | 0.57 | 0.65 |
| walker+go_with_push | 0.52 | 0.59 | 436 | 0.21 | 0.10 | 0.27 | 1.14 | 0.90 | 0.040 / 0.126 | 0.70 | 0.57 |
| walker+hands_toward_push | 0.34 | 0.37 | 701 | 0.17 | 0.09 | 0.60 | 0.94 | 0.81 | 0.042 / 0.113 | 0.51 | 0.69 |
| walker+hands_tuck | 0.33 | 0.36 | 688 | 0.18 | 0.09 | 0.63 | 0.89 | 0.76 | 0.041 / 0.107 | 0.52 | 0.69 |
| walker+lean_into_push | 0.39 | 0.42 | 558 | 0.21 | 0.09 | 0.27 | 1.22 | 0.77 | 0.038 / 0.123 | 0.51 | 0.63 |
| walker+slow | 0.35 | 0.37 | 678 | 0.15 | 0.08 | 0.64 | 0.82 | 0.73 | 0.034 / 0.105 | 0.45 | 0.71 |
| walker+stop | 0.30 | 0.33 | 591 | 0.12 | 0.07 | 0.74 | 0.58 | 0.67 | 0.032 / 0.098 | 0.42 | 0.75 |
| walker+stop_hands_tuck | 0.27 | 0.31 | 692 | 0.18 | 0.08 | 0.70 | 0.52 | 0.71 | 0.040 / 0.102 | 0.49 | 0.71 |
| walker+turn_away | 0.35 | 0.39 | 546 | 0.22 | 0.09 | 0.26 | 1.42 | 1.28 | 0.037 / 0.121 | 0.51 | 0.64 |

## Filter off, support

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | nan | nan | nan | 0.09 | 0.12 | 0.70 | 0.82 | nan | 0.033 / 0.098 | 0.44 | 0.81 |
| supervisor | nan | nan | nan | 0.09 | 0.12 | 0.70 | 0.82 | nan | 0.033 / 0.098 | 0.44 | 0.81 |
| force_walker_K0 | nan | nan | nan | 0.38 | 0.00 | 0.56 | 0.79 | nan | 0.069 / 0.233 | 0.21 | 0.62 |
| force_walker_K100 | nan | nan | nan | 0.39 | 0.01 | 0.51 | 0.84 | nan | 0.071 / 0.240 | 0.19 | 0.61 |
| force_walker_K300 | nan | nan | nan | 0.39 | 0.00 | 0.55 | 0.80 | nan | 0.071 / 0.240 | 0.16 | 0.61 |
| command_oracle | nan | nan | nan | 0.03 | 0.04 | 0.72 | 0.82 | nan | 0.030 / 0.091 | 0.43 | 0.93 |
| force_walker_K100_fullgain | nan | nan | nan | 0.81 | 0.03 | 0.02 | 1.72 | nan | 0.157 / 0.428 | 0.23 | 0.18 |
| walker+back_off | nan | nan | nan | 0.13 | 0.14 | 0.29 | 1.06 | nan | 0.037 / 0.106 | 0.54 | 0.75 |
| walker+go_with_push | nan | nan | nan | 0.13 | 0.15 | 0.32 | 1.02 | nan | 0.039 / 0.112 | 0.69 | 0.74 |
| walker+hands_toward_push | nan | nan | nan | 0.12 | 0.12 | 0.70 | 0.89 | nan | 0.048 / 0.109 | 0.48 | 0.80 |
| walker+hands_tuck | nan | nan | nan | 0.13 | 0.10 | 0.68 | 0.91 | nan | 0.050 / 0.107 | 0.53 | 0.81 |
| walker+lean_into_push | nan | nan | nan | 0.12 | 0.13 | 0.31 | 1.12 | nan | 0.036 / 0.106 | 0.49 | 0.75 |
| walker+slow | nan | nan | nan | 0.09 | 0.12 | 0.71 | 0.82 | nan | 0.033 / 0.097 | 0.46 | 0.82 |
| walker+stop | nan | nan | nan | 0.07 | 0.09 | 0.80 | 0.52 | nan | 0.031 / 0.091 | 0.39 | 0.87 |
| walker+stop_hands_tuck | nan | nan | nan | 0.10 | 0.10 | 0.76 | 0.46 | nan | 0.048 / 0.100 | 0.50 | 0.84 |
| walker+turn_away | nan | nan | nan | 0.15 | 0.14 | 0.32 | 1.21 | nan | 0.037 / 0.111 | 0.49 | 0.73 |

## Filter off, person_beside

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.25 | 0.41 | 523 | 0.06 | 0.00 | 0.68 | 0.82 | 0.82 | 0.029 / 0.090 | nan | 0.71 |
| supervisor | 0.25 | 0.41 | 500 | 0.06 | 0.00 | 0.68 | 0.82 | 0.82 | 0.029 / 0.090 | nan | 0.72 |
| force_walker_K0 | 0.08 | 0.15 | 191 | 0.39 | 0.00 | 0.56 | 0.80 | 0.38 | 0.072 / 0.242 | nan | 0.59 |
| force_walker_K100 | 0.09 | 0.13 | 295 | 0.43 | 0.00 | 0.51 | 0.70 | 0.35 | 0.072 / 0.246 | nan | 0.55 |
| force_walker_K300 | 0.09 | 0.11 | 301 | 0.46 | 0.00 | 0.53 | 0.80 | 0.33 | 0.074 / 0.249 | nan | 0.53 |
| command_oracle | 0.17 | 0.26 | 340 | 0.00 | 0.00 | 0.66 | 0.80 | 0.80 | 0.030 / 0.089 | nan | 0.83 |
| force_walker_K100_fullgain | 0.14 | 0.19 | 313 | 0.86 | 0.00 | 0.01 | 2.08 | 0.88 | 0.157 / 0.432 | nan | 0.12 |
| walker+back_off | 0.29 | 0.45 | 411 | 0.13 | 0.00 | 0.26 | 1.16 | 0.84 | 0.035 / 0.102 | nan | 0.62 |
| walker+go_with_push | 0.36 | 0.71 | 155 | 0.14 | 0.00 | 0.29 | 1.02 | 1.04 | 0.036 / 0.106 | nan | 0.54 |
| walker+hands_toward_push | 0.25 | 0.48 | 166 | 0.08 | 0.00 | 0.64 | 0.94 | 1.16 | 0.046 / 0.104 | nan | 0.72 |
| walker+hands_tuck | 0.27 | 0.32 | 619 | 0.13 | 0.00 | 0.61 | 0.94 | 0.95 | 0.048 / 0.103 | nan | 0.67 |
| walker+lean_into_push | 0.28 | 0.45 | 429 | 0.11 | 0.00 | 0.30 | 1.13 | 0.88 | 0.035 / 0.104 | nan | 0.63 |
| walker+slow | 0.26 | 0.42 | 454 | 0.06 | 0.00 | 0.70 | 0.84 | 0.82 | 0.030 / 0.090 | nan | 0.73 |
| walker+stop | 0.21 | 0.32 | 508 | 0.00 | 0.00 | 0.78 | 0.52 | 0.72 | 0.025 / 0.080 | nan | 0.79 |
| walker+stop_hands_tuck | 0.22 | 0.28 | 550 | 0.05 | 0.00 | 0.70 | 0.50 | 0.86 | 0.047 / 0.098 | nan | 0.74 |
| walker+turn_away | 0.26 | 0.40 | 455 | 0.15 | 0.00 | 0.29 | 1.28 | 0.90 | 0.036 / 0.109 | nan | 0.64 |

## Filter off, person_behind

| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |
|---|---|---|---|---|---|---|---|---|---|---|---|
| walker | 0.34 | 0.36 | 617 | 0.20 | 0.07 | 0.60 | 0.94 | 0.66 | 0.043 / 0.120 | 0.46 | 0.62 |
| supervisor | 0.34 | 0.36 | 617 | 0.20 | 0.07 | 0.60 | 0.94 | 0.66 | 0.043 / 0.120 | 0.46 | 0.62 |
| force_walker_K0 | 0.06 | 0.07 | 268 | 0.47 | 0.02 | 0.50 | 0.77 | 0.01 | 0.078 / 0.261 | 0.20 | 0.51 |
| force_walker_K100 | 0.05 | 0.05 | 504 | 0.49 | 0.02 | 0.42 | 0.82 | 0.00 | 0.080 / 0.267 | 0.18 | 0.49 |
| force_walker_K300 | 0.04 | 0.04 | 365 | 0.50 | 0.02 | 0.46 | 0.87 | 0.00 | 0.080 / 0.270 | 0.17 | 0.50 |
| command_oracle | 0.19 | 0.23 | 496 | 0.05 | 0.07 | 0.65 | 0.82 | 0.54 | 0.038 / 0.107 | 0.41 | 0.79 |
| force_walker_K100_fullgain | 0.03 | 0.03 | 286 | 0.91 | 0.00 | 0.00 | 2.76 | 0.03 | 0.168 / 0.447 | 0.23 | 0.09 |
| walker+back_off | 0.41 | 0.45 | 703 | 0.27 | 0.09 | 0.24 | 1.37 | 0.66 | 0.049 / 0.132 | 0.59 | 0.55 |
| walker+go_with_push | 0.50 | 0.56 | 368 | 0.25 | 0.09 | 0.27 | 1.12 | 0.80 | 0.053 / 0.141 | 0.75 | 0.44 |
| walker+hands_toward_push | 0.35 | 0.38 | 625 | 0.19 | 0.09 | 0.58 | 0.94 | 0.67 | 0.057 / 0.127 | 0.52 | 0.63 |
| walker+hands_tuck | 0.36 | 0.39 | 559 | 0.23 | 0.10 | 0.56 | 0.98 | 0.72 | 0.060 / 0.131 | 0.52 | 0.61 |
| walker+lean_into_push | 0.34 | 0.38 | 512 | 0.27 | 0.08 | 0.25 | 1.14 | 0.71 | 0.049 / 0.133 | 0.50 | 0.59 |
| walker+slow | 0.37 | 0.39 | 540 | 0.17 | 0.08 | 0.61 | 0.92 | 0.70 | 0.042 / 0.118 | 0.50 | 0.62 |
| walker+stop | 0.27 | 0.32 | 774 | 0.14 | 0.09 | 0.70 | 0.58 | 0.63 | 0.041 / 0.112 | 0.43 | 0.71 |
| walker+stop_hands_tuck | 0.34 | 0.38 | 528 | 0.18 | 0.11 | 0.66 | 0.52 | 0.67 | 0.058 / 0.125 | 0.51 | 0.66 |
| walker+turn_away | 0.33 | 0.40 | 614 | 0.27 | 0.11 | 0.29 | 1.38 | 0.72 | 0.049 / 0.137 | 0.51 | 0.58 |

## Avoidability (person states)

```
{
 "person_behind": {
  "n": 256,
  "no_conflict": 0.65625,
  "avoidable": 0.2421875,
  "avoidable_only_by_falling": 0.1015625,
  "unavoidable": 0.0
 },
 "person_beside": {
  "n": 256,
  "no_conflict": 0.74609375,
  "avoidable": 0.1640625,
  "avoidable_only_by_falling": 0.0859375,
  "unavoidable": 0.00390625
 },
 "all": {
  "n": 512,
  "no_conflict": 0.701171875,
  "avoidable": 0.203125,
  "avoidable_only_by_falling": 0.09375,
  "unavoidable": 0.001953125
 },
 "avoidable_found_by": {
  "force_walker_K0|off": 0.7115384615384616,
  "force_walker_K100|off": 0.7115384615384616,
  "force_walker_K300|off": 0.7115384615384616,
  "walker|on_applied_obs": 0.0673076923076923,
  "supervisor|on": 0.038461538461538464,
  "walker|on": 0.038461538461538464,
  "supervisor|off": 0.009615384615384616
 },
 "avoidable_missed_by_all_deployable": 0.25,
 "avoidable_safe_actions": {
  "walker+stop": 0.7788461538461539,
  "force_walker_K0": 0.7115384615384616,
  "force_walker_K100": 0.7115384615384616,
  "force_walker_K300": 0.7115384615384616,
  "walker+stop_hands_tuck": 0.6634615384615384,
  "force_walker_K100_fullgain": 0.3942307692307692,
  "walker+turn_away": 0.2692307692307692,
  "walker+back_off": 0.2692307692307692,
  "walker+lean_into_push": 0.20192307692307693,
  "walker+hands_toward_push": 0.18269230769230768,
  "walker+hands_tuck": 0.15384615384615385,
  "walker": 0.10576923076923077,
  "walker+go_with_push": 0.08653846153846154,
  "walker+slow": 0.0673076923076923,
  "supervisor": 0.04807692307692308
 },
 "by_disturbance": {
  "impulse20": {
   "no_conflict": 123,
   "avoidable": 5
  },
  "impulse35": {
   "no_conflict": 99,
   "avoidable": 28,
   "avoidable_only_by_falling": 1
  },
  "push60": {
   "avoidable": 55,
   "no_conflict": 73
  },
  "push120": {
   "avoidable_only_by_falling": 47,
   "no_conflict": 64,
   "unavoidable": 1,
   "avoidable": 16
  }
 },
 "by_layout": {
  "person_y0.75_dx0.0": {
   "no_conflict": 38,
   "avoidable": 16,
   "avoidable_only_by_falling": 9,
   "unavoidable": 1
  },
  "box_d0.45_person_behind": {
   "no_conflict": 40,
   "avoidable": 17,
   "avoidable_only_by_falling": 7
  },
  "person_y0.75_dx0.5": {
   "no_conflict": 49,
   "avoidable": 11,
   "avoidable_only_by_falling": 4
  },
  "box_d0.7_person_behind": {
   "no_conflict": 46,
   "avoidable": 12,
   "avoidable_only_by_falling": 6
  },
  "person_y1.05_dx0.0": {
   "no_conflict": 50,
   "avoidable": 9,
   "avoidable_only_by_falling": 5
  },
  "chair_d0.45_person_behind": {
   "no_conflict": 36,
   "avoidable": 20,
   "avoidable_only_by_falling": 8
  },
  "person_y1.05_dx0.5": {
   "no_conflict": 54,
   "avoidable": 6,
   "avoidable_only_by_falling": 4
  },
  "chair_d0.7_person_behind": {
   "no_conflict": 46,
   "avoidable": 13,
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
   "helped": 28,
   "hindered": 12,
   "p": 0.01658900337497471
  },
  "fall": {
   "helped": 0,
   "hindered": 610,
   "p": 3.1853892338228784e-12
  },
  "not_recovered": {
   "helped": 0,
   "hindered": 557,
   "p": 2.5656155459452523e-12
  },
  "d_t_recover_median": NaN,
  "arm_approach_off": 0.1916922139914064,
  "arm_approach_on": 0.24147950005502627,
  "rate_arms_off": 0.07162661554839175,
  "rate_arms_on": 0.0725815513772549,
  "filter_rate_frac": 0.5033774172574574,
  "filter_cap_frac": 0.08352003964865884
 },
 "force_walker_K100|on": {
  "n": 1024,
  "harm": {
   "helped": 30,
   "hindered": 13,
   "p": 0.0137181850586785
  },
  "fall": {
   "helped": 0,
   "hindered": 588,
   "p": 4.100989937726047e-12
  },
  "not_recovered": {
   "helped": 0,
   "hindered": 500,
   "p": 2.7853656906071996e-12
  },
  "d_t_recover_median": NaN,
  "arm_approach_off": 0.17323554350638304,
  "arm_approach_on": 0.2236104021588575,
  "rate_arms_off": 0.07373701774100841,
  "rate_arms_on": 0.07302386433255009,
  "filter_rate_frac": 0.526065463643982,
  "filter_cap_frac": 0.08074656492216359
 },
 "force_walker_K100_fullgain|on": {
  "n": 1024,
  "harm": {
   "helped": 22,
   "hindered": 36,
   "p": 0.08694889972991099
  },
  "fall": {
   "helped": 86,
   "hindered": 104,
   "p": 0.2173561879393427
  },
  "not_recovered": {
   "helped": 7,
   "hindered": 12,
   "p": 0.359283447265625
  },
  "d_t_recover_median": NaN,
  "arm_approach_off": 0.45714917847639563,
  "arm_approach_on": 0.3269939605639462,
  "rate_arms_off": 0.1597496690079945,
  "rate_arms_on": 0.10365822255044715,
  "filter_rate_frac": 0.7400430841155758,
  "filter_cap_frac": 0.02326945884735183
 },
 "force_walker_K300|on": {
  "n": 1024,
  "harm": {
   "helped": 24,
   "hindered": 15,
   "p": 0.19959086691960692
  },
  "fall": {
   "helped": 0,
   "hindered": 578,
   "p": 2.6508282024308937e-12
  },
  "not_recovered": {
   "helped": 0,
   "hindered": 536,
   "p": 2.433221281639268e-12
  },
  "d_t_recover_median": NaN,
  "arm_approach_off": 0.1669900996123861,
  "arm_approach_on": 0.21152211004820043,
  "rate_arms_off": 0.07414065669886304,
  "rate_arms_on": 0.0728439343110773,
  "filter_rate_frac": 0.5176541765827766,
  "filter_cap_frac": 0.07530708112465079
 },
 "supervisor|on": {
  "n": 1024,
  "harm": {
   "helped": 10,
   "hindered": 35,
   "p": 0.00024708778460080794
  },
  "fall": {
   "helped": 24,
   "hindered": 111,
   "p": 1.1331322341928527e-12
  },
  "not_recovered": {
   "helped": 31,
   "hindered": 73,
   "p": 4.6569869697466e-05
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.7397462464197617,
  "arm_approach_on": 0.7093566976912347,
  "rate_arms_off": 0.034863355276583546,
  "rate_arms_on": 0.034247654078828696,
  "filter_rate_frac": 0.1476513615641105,
  "filter_cap_frac": 0.04581105024846253
 },
 "walker|on": {
  "n": 1024,
  "harm": {
   "helped": 10,
   "hindered": 34,
   "p": 0.00038813090293388086
  },
  "fall": {
   "helped": 24,
   "hindered": 111,
   "p": 1.1331322341928527e-12
  },
  "not_recovered": {
   "helped": 31,
   "hindered": 75,
   "p": 2.2954512916817195e-05
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.7398138470232196,
  "arm_approach_on": 0.7100012413169797,
  "rate_arms_off": 0.03486884904207268,
  "rate_arms_on": 0.03428121281935066,
  "filter_rate_frac": 0.1476914256666746,
  "filter_cap_frac": 0.04525015281256509
 },
 "walker+back_off|on": {
  "n": 1024,
  "harm": {
   "helped": 22,
   "hindered": 44,
   "p": 0.00921048969455458
  },
  "fall": {
   "helped": 53,
   "hindered": 66,
   "p": 0.2712483377594046
  },
  "not_recovered": {
   "helped": 47,
   "hindered": 28,
   "p": 0.03695490402736831
  },
  "d_t_recover_median": -0.19999999999999574,
  "arm_approach_off": 0.7517963952173973,
  "arm_approach_on": 0.8169154302278819,
  "rate_arms_off": 0.03951664680745217,
  "rate_arms_on": 0.035829434099406324,
  "filter_rate_frac": 0.1482541616657504,
  "filter_cap_frac": 0.051799234737178124
 },
 "walker+go_with_push|on": {
  "n": 1024,
  "harm": {
   "helped": 40,
   "hindered": 88,
   "p": 2.662995749743159e-05
  },
  "fall": {
   "helped": 54,
   "hindered": 99,
   "p": 0.0003429793228425238
  },
  "not_recovered": {
   "helped": 22,
   "hindered": 49,
   "p": 0.0018204049356112858
  },
  "d_t_recover_median": 0.019999999999999574,
  "arm_approach_off": 0.9183894387698159,
  "arm_approach_on": 0.8977514963367883,
  "rate_arms_off": 0.04214664195831118,
  "rate_arms_on": 0.0403883968669307,
  "filter_rate_frac": 0.19320355377053303,
  "filter_cap_frac": 0.07662462806928301
 },
 "walker+hands_toward_push|on": {
  "n": 1024,
  "harm": {
   "helped": 7,
   "hindered": 27,
   "p": 0.0008213953115046024
  },
  "fall": {
   "helped": 31,
   "hindered": 72,
   "p": 6.59633262692302e-05
  },
  "not_recovered": {
   "helped": 38,
   "hindered": 88,
   "p": 9.84803816693537e-06
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.9160935545187905,
  "arm_approach_on": 0.8148767404457984,
  "rate_arms_off": 0.04979657458982163,
  "rate_arms_on": 0.04209344464430663,
  "filter_rate_frac": 0.20361652655729512,
  "filter_cap_frac": 0.069376740204368
 },
 "walker+hands_tuck|on": {
  "n": 1024,
  "harm": {
   "helped": 9,
   "hindered": 18,
   "p": 0.12207812070846558
  },
  "fall": {
   "helped": 25,
   "hindered": 53,
   "p": 0.00203114037416273
  },
  "not_recovered": {
   "helped": 45,
   "hindered": 52,
   "p": 0.5426101580458746
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.8325885613838979,
  "arm_approach_on": 0.7591025196853409,
  "rate_arms_off": 0.05195435246201828,
  "rate_arms_on": 0.0412472423589813,
  "filter_rate_frac": 0.16602953129647324,
  "filter_cap_frac": 0.04170229941710048
 },
 "walker+lean_into_push|on": {
  "n": 1024,
  "harm": {
   "helped": 18,
   "hindered": 57,
   "p": 7.2441565137744585e-06
  },
  "fall": {
   "helped": 47,
   "hindered": 98,
   "p": 2.7552798008747868e-05
  },
  "not_recovered": {
   "helped": 15,
   "hindered": 39,
   "p": 0.0014962588853935088
  },
  "d_t_recover_median": 0.11999999999999744,
  "arm_approach_off": 0.7969393702706922,
  "arm_approach_on": 0.7718347392126712,
  "rate_arms_off": 0.03919538830962435,
  "rate_arms_on": 0.03780646297978591,
  "filter_rate_frac": 0.15015685697165665,
  "filter_cap_frac": 0.05003447120510076
 },
 "walker+slow|on": {
  "n": 1024,
  "harm": {
   "helped": 12,
   "hindered": 29,
   "p": 0.011507789735333063
  },
  "fall": {
   "helped": 27,
   "hindered": 72,
   "p": 6.900699085772485e-06
  },
  "not_recovered": {
   "helped": 36,
   "hindered": 84,
   "p": 1.3897012121027624e-05
  },
  "d_t_recover_median": -0.03999999999999915,
  "arm_approach_off": 0.7609425097358422,
  "arm_approach_on": 0.7319184454205503,
  "rate_arms_off": 0.03450836145591769,
  "rate_arms_on": 0.033570346447549845,
  "filter_rate_frac": 0.14686137938431038,
  "filter_cap_frac": 0.04673304970952255
 },
 "walker+stop|on": {
  "n": 1024,
  "harm": {
   "helped": 5,
   "hindered": 34,
   "p": 2.4299079086631536e-06
  },
  "fall": {
   "helped": 22,
   "hindered": 72,
   "p": 2.2605981543610285e-07
  },
  "not_recovered": {
   "helped": 40,
   "hindered": 71,
   "p": 0.004195534185394854
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.6764234746093125,
  "arm_approach_on": 0.6721097342847222,
  "rate_arms_off": 0.032278839176001356,
  "rate_arms_on": 0.03228846615337436,
  "filter_rate_frac": 0.14169990624658968,
  "filter_cap_frac": 0.04110013114874271
 },
 "walker+stop_hands_tuck|on": {
  "n": 1024,
  "harm": {
   "helped": 16,
   "hindered": 14,
   "p": 0.855535551905632
  },
  "fall": {
   "helped": 25,
   "hindered": 102,
   "p": 3.1206658992903836e-12
  },
  "not_recovered": {
   "helped": 36,
   "hindered": 56,
   "p": 0.047011561644854
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.7613034041389742,
  "arm_approach_on": 0.7077138407259876,
  "rate_arms_off": 0.05028796026567994,
  "rate_arms_on": 0.03961624433026907,
  "filter_rate_frac": 0.1656437194102762,
  "filter_cap_frac": 0.04154531383283917
 },
 "walker+turn_away|on": {
  "n": 1024,
  "harm": {
   "helped": 14,
   "hindered": 41,
   "p": 0.0003552811186314786
  },
  "fall": {
   "helped": 46,
   "hindered": 87,
   "p": 0.0004772225240720683
  },
  "not_recovered": {
   "helped": 14,
   "hindered": 55,
   "p": 6.921916920059638e-07
  },
  "d_t_recover_median": -0.019999999999999574,
  "arm_approach_off": 0.8083264018666164,
  "arm_approach_on": 1.2779974610033649,
  "rate_arms_off": 0.03999673477537943,
  "rate_arms_on": 0.03684426403161529,
  "filter_rate_frac": 0.14687301119930285,
  "filter_cap_frac": 0.04193151117646076
 },
 "walker|on_applied_obs": {
  "n": 1024,
  "harm": {
   "helped": 12,
   "hindered": 47,
   "p": 5.1256292496887346e-06
  },
  "fall": {
   "helped": 14,
   "hindered": 116,
   "p": 7.380343677887176e-13
  },
  "not_recovered": {
   "helped": 35,
   "hindered": 110,
   "p": 3.187757024012109e-10
  },
  "d_t_recover_median": 0.0,
  "arm_approach_off": 0.7398138470232196,
  "arm_approach_on": 0.734758426440737,
  "rate_arms_off": 0.03486884904207268,
  "rate_arms_on": 0.03282162195544576,
  "filter_rate_frac": 0.1379119143569937,
  "filter_cap_frac": 0.0558097602240946
 }
}
```