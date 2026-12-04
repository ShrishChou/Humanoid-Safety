# Milestone 3 — baseline difficulty (nominal walker, no supervisor)

Trials: 3840 push rows (3456 pushed, 384 unpushed references; reference falls: 0), 216 slip rows.

## Severity bands per (direction, impulse) cell over 12 gait-phase onsets

| condition | easy | recoverable | severe |
|---|---|---|---|
| stand / chest | 54 | 4 | 14 |
| stand / pelvis | 71 | 1 | 0 |
| walk 0.6 / chest | 48 | 12 | 12 |
| walk 0.6 / pelvis | 68 | 4 | 0 |

## Fall threshold (lowest impulse with any fall / with all falls), N·s

| condition | dir | first fall | always falls |
|---|---|---|---|
| stand / pelvis | 0° | - | - |
| stand / pelvis | 45° | - | - |
| stand / pelvis | 90° | - | - |
| stand / pelvis | 135° | - | - |
| stand / pelvis | 180° | - | - |
| stand / pelvis | 225° | 60 | - |
| stand / pelvis | 270° | - | - |
| stand / pelvis | 315° | - | - |
| stand / chest | 0° | 50 | 50 |
| stand / chest | 45° | 50 | 60 |
| stand / chest | 90° | 50 | 50 |
| stand / chest | 135° | 50 | 50 |
| stand / chest | 180° | 40 | 50 |
| stand / chest | 225° | 40 | 50 |
| stand / chest | 270° | 40 | 50 |
| stand / chest | 315° | 60 | 60 |
| walk 0.6 / pelvis | 0° | 60 | - |
| walk 0.6 / pelvis | 45° | 50 | - |
| walk 0.6 / pelvis | 90° | 60 | - |
| walk 0.6 / pelvis | 135° | - | - |
| walk 0.6 / pelvis | 180° | - | - |
| walk 0.6 / pelvis | 225° | - | - |
| walk 0.6 / pelvis | 270° | - | - |
| walk 0.6 / pelvis | 315° | 60 | - |
| walk 0.6 / chest | 0° | 40 | 50 |
| walk 0.6 / chest | 45° | 40 | 50 |
| walk 0.6 / chest | 90° | 40 | 50 |
| walk 0.6 / chest | 135° | 40 | 60 |
| walk 0.6 / chest | 180° | 40 | 50 |
| walk 0.6 / chest | 225° | 40 | - |
| walk 0.6 / chest | 270° | 40 | 60 |
| walk 0.6 / chest | 315° | 40 | 50 |

## Walking 0.6 m/s, lateral pushes: fall rate by support at onset

| push dir | LS | DS | RS |
|---|---|---|---|
| 90° | 0.11 (n=72) | 0.14 (n=36) | 0.19 (n=108) |
| 270° | 0.12 (n=72) | 0.11 (n=36) | 0.11 (n=108) |

## Slip patch

| speed | μ=0.02 | μ=0.05 | μ=0.1 | μ=0.2 | μ=0.4 | μ=1 |
|---|---|---|---|---|---|---|
| 0.3 | 0.67 fall, slip 2.69 m/s | 0.67 fall, slip 2.54 m/s | 0.50 fall, slip 2.34 m/s | 0.33 fall, slip 1.44 m/s | 0.00 fall, slip 0.09 m/s | 0.00 fall, slip 0.07 m/s |
| 0.6 | 1.00 fall, slip 3.16 m/s | 0.50 fall, slip 2.87 m/s | 0.50 fall, slip 2.96 m/s | 0.58 fall, slip 1.74 m/s | 0.00 fall, slip 0.16 m/s | 0.00 fall, slip 0.14 m/s |
| 1.0 | 0.75 fall, slip 3.14 m/s | 0.75 fall, slip 2.78 m/s | 0.42 fall, slip 2.86 m/s | 0.42 fall, slip 1.65 m/s | 0.00 fall, slip 0.16 m/s | 0.00 fall, slip 0.14 m/s |

Slip rows with zero patch-contact ticks (placement missed): 0

Matched video cases written: 38 (video_cases.csv)
