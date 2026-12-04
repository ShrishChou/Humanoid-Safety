# Milestone 3 — baseline difficulty (nominal walker, no supervisor)

Trials: 3840 push rows (3456 pushed, 384 unpushed references; reference falls: 0), 216 slip rows.

## Severity bands per (direction, impulse) cell over 12 gait-phase onsets

| condition | easy | recoverable | severe |
|---|---|---|---|
| stand / chest | 37 | 1 | 34 |
| stand / pelvis | 66 | 1 | 5 |
| walk 0.6 / chest | 31 | 11 | 30 |
| walk 0.6 / pelvis | 53 | 19 | 0 |

## Fall threshold (lowest impulse with any fall / with all falls), N·s

| condition | dir | first fall | always falls |
|---|---|---|---|
| stand / pelvis | 0° | 50 | 60 |
| stand / pelvis | 45° | - | - |
| stand / pelvis | 90° | - | - |
| stand / pelvis | 135° | - | - |
| stand / pelvis | 180° | 40 | 40 |
| stand / pelvis | 225° | 60 | 60 |
| stand / pelvis | 270° | - | - |
| stand / pelvis | 315° | - | - |
| stand / chest | 0° | 30 | 30 |
| stand / chest | 45° | 25 | 30 |
| stand / chest | 90° | 40 | 40 |
| stand / chest | 135° | 30 | 30 |
| stand / chest | 180° | 20 | 20 |
| stand / chest | 225° | 30 | 30 |
| stand / chest | 270° | 40 | 40 |
| stand / chest | 315° | 20 | 20 |
| walk 0.6 / pelvis | 0° | 40 | - |
| walk 0.6 / pelvis | 45° | 40 | - |
| walk 0.6 / pelvis | 90° | 40 | - |
| walk 0.6 / pelvis | 135° | - | - |
| walk 0.6 / pelvis | 180° | 50 | - |
| walk 0.6 / pelvis | 225° | 60 | - |
| walk 0.6 / pelvis | 270° | 40 | - |
| walk 0.6 / pelvis | 315° | 30 | - |
| walk 0.6 / chest | 0° | 25 | 25 |
| walk 0.6 / chest | 45° | 25 | 30 |
| walk 0.6 / chest | 90° | 20 | 30 |
| walk 0.6 / chest | 135° | 30 | 40 |
| walk 0.6 / chest | 180° | 20 | 30 |
| walk 0.6 / chest | 225° | 30 | 40 |
| walk 0.6 / chest | 270° | 20 | 40 |
| walk 0.6 / chest | 315° | 20 | 30 |

## Walking 0.6 m/s, lateral pushes: fall rate by support at onset

| push dir | LS | DS | RS |
|---|---|---|---|
| 90° | 0.31 (n=72) | 0.26 (n=72) | 0.36 (n=72) |
| 270° | 0.24 (n=72) | 0.22 (n=72) | 0.29 (n=72) |

## Slip patch

| speed | μ=0.02 | μ=0.05 | μ=0.1 | μ=0.2 | μ=0.4 | μ=1 |
|---|---|---|---|---|---|---|
| 0.3 | 1.00 fall, slip 1.57 m/s | 0.42 fall, slip 1.93 m/s | 0.00 fall, slip 1.53 m/s | 0.00 fall, slip 0.29 m/s | 0.00 fall, slip 0.10 m/s | 0.00 fall, slip 0.05 m/s |
| 0.6 | 0.92 fall, slip 1.77 m/s | 0.58 fall, slip 1.77 m/s | 0.08 fall, slip 1.04 m/s | 0.00 fall, slip 0.66 m/s | 0.00 fall, slip 0.26 m/s | 0.00 fall, slip 0.14 m/s |
| 1.0 | 1.00 fall, slip 2.08 m/s | 0.83 fall, slip 2.32 m/s | 0.33 fall, slip 1.42 m/s | 0.00 fall, slip 0.97 m/s | 0.00 fall, slip 0.30 m/s | 0.00 fall, slip 0.26 m/s |

Slip rows with zero patch-contact ticks (placement missed): 0

Matched video cases written: 38 (video_cases.csv)
