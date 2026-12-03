# Milestone 3 — baseline difficulty (nominal walker, no supervisor)

Trials: 3840 push rows (3456 pushed, 384 unpushed references; reference falls: 0), 216 slip rows.

## Severity bands per (direction, impulse) cell over 12 gait-phase onsets

| condition | easy | recoverable | severe |
|---|---|---|---|
| stand / chest | 46 | 4 | 22 |
| stand / pelvis | 67 | 4 | 1 |
| walk 0.6 / chest | 42 | 6 | 24 |
| walk 0.6 / pelvis | 57 | 14 | 1 |

## Fall threshold (lowest impulse with any fall / with all falls), N·s

| condition | dir | first fall | always falls |
|---|---|---|---|
| stand / pelvis | 0° | 40 | - |
| stand / pelvis | 45° | - | - |
| stand / pelvis | 90° | - | - |
| stand / pelvis | 135° | 40 | 60 |
| stand / pelvis | 180° | - | - |
| stand / pelvis | 225° | - | - |
| stand / pelvis | 270° | - | - |
| stand / pelvis | 315° | - | - |
| stand / chest | 0° | 25 | 30 |
| stand / chest | 45° | 40 | 50 |
| stand / chest | 90° | 40 | 40 |
| stand / chest | 135° | 40 | 40 |
| stand / chest | 180° | 40 | 40 |
| stand / chest | 225° | 40 | 40 |
| stand / chest | 270° | 40 | 50 |
| stand / chest | 315° | 40 | 50 |
| walk 0.6 / pelvis | 0° | 60 | - |
| walk 0.6 / pelvis | 45° | 50 | - |
| walk 0.6 / pelvis | 90° | 40 | - |
| walk 0.6 / pelvis | 135° | 50 | - |
| walk 0.6 / pelvis | 180° | 60 | - |
| walk 0.6 / pelvis | 225° | 50 | - |
| walk 0.6 / pelvis | 270° | 50 | 60 |
| walk 0.6 / pelvis | 315° | 50 | - |
| walk 0.6 / chest | 0° | 30 | 40 |
| walk 0.6 / chest | 45° | 40 | 40 |
| walk 0.6 / chest | 90° | 30 | 40 |
| walk 0.6 / chest | 135° | 25 | 40 |
| walk 0.6 / chest | 180° | 40 | 40 |
| walk 0.6 / chest | 225° | 40 | 40 |
| walk 0.6 / chest | 270° | 30 | 40 |
| walk 0.6 / chest | 315° | 30 | 40 |

## Walking 0.6 m/s, lateral pushes: fall rate by support at onset

| push dir | LS | DS | RS |
|---|---|---|---|
| 90° | 0.19 (n=36) | 0.29 (n=72) | 0.32 (n=108) |
| 270° | 0.25 (n=36) | 0.28 (n=72) | 0.27 (n=108) |

## Slip patch

| speed | μ=0.02 | μ=0.05 | μ=0.1 | μ=0.2 | μ=0.4 | μ=1 |
|---|---|---|---|---|---|---|
| 0.3 | 1.00 fall, slip 2.14 m/s | 0.67 fall, slip 2.35 m/s | 0.58 fall, slip 2.07 m/s | 0.08 fall, slip 0.74 m/s | 0.00 fall, slip 0.10 m/s | 0.00 fall, slip 0.06 m/s |
| 0.6 | 1.00 fall, slip 2.42 m/s | 1.00 fall, slip 2.37 m/s | 0.75 fall, slip 2.15 m/s | 0.00 fall, slip 0.27 m/s | 0.00 fall, slip 0.14 m/s | 0.00 fall, slip 0.12 m/s |
| 1.0 | 0.58 fall, slip 2.67 m/s | 0.83 fall, slip 2.49 m/s | 0.42 fall, slip 1.81 m/s | 0.00 fall, slip 0.38 m/s | 0.00 fall, slip 0.35 m/s | 0.00 fall, slip 0.36 m/s |

Slip rows with zero patch-contact ticks (placement missed): 0

Matched video cases written: 38 (video_cases.csv)
