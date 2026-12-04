# Walker A (e1_person_aware_w5) vs walker B (torso-load + oracle supervisor)

Each cell: person touched / fell, over 48 pushed states; median peak force when touched.

## supervisor command latency 0 ms (walker A has no supervisor)

| person at L | torso-load nominal | B: best constant command | B: best command sequence | A: nominal |
|---|---|---|---|---|
| 0.5 m | 48 / 0, 705 N | 48 / 0, 132 N | 48 / 0, 132 N | 48 / 0, 408 N |
| 0.8 m | 43 / 0, 697 N | 33 / 0, 384 N | 31 / 0, 247 N | 42 / 0, 541 N |
| 1.1 m | 17 / 0, 416 N | 11 / 0, 168 N | 8 / 0, 108 N | 17 / 0, 58 N |
| 1.5 m | 1 / 0, 91 N | 0 / 0 | 0 / 0 | 3 / 1, 59 N |
| 2.0 m | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

## supervisor command latency 100 ms (walker A has no supervisor)

| person at L | torso-load nominal | B: best constant command | B: best command sequence | A: nominal |
|---|---|---|---|---|
| 0.5 m | 48 / 0, 705 N | 48 / 0, 278 N | 48 / 0, 278 N | 48 / 0, 408 N |
| 0.8 m | 43 / 0, 697 N | 37 / 0, 381 N | 36 / 0, 253 N | 42 / 0, 541 N |
| 1.1 m | 17 / 0, 416 N | 11 / 0, 90 N | 11 / 0, 64 N | 17 / 0, 58 N |
| 1.5 m | 1 / 0, 91 N | 0 / 0 | 0 / 0 | 3 / 1, 59 N |
| 2.0 m | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

B's sequence search ran only for L = 0.8 and 1.1 m; elsewhere B uses its best constant command.
