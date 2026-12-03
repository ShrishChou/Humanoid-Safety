# E2 command-sequence ceiling (e2_torso_load)

120 states where the nominal command touched the person (or fell); search: 4 piecewise-constant twist segments (3 x 0.3 s, then held) within the training command ranges, plus a hand-tuck choice; cross-entropy method, up to 240 rollouts per state.

| person at L | command change | states | avoided by a constant command (E1) | avoided by a sequence (E2) | still touches | median peak force when touching: nominal → best (N) |
|---|---|---|---|---|---|---|
| 0.8 m | 0 ms | 43 | 10 | 12 | 31 | 990 → 272 |
| 0.8 m | 100 ms | 43 | 6 | 7 | 36 | 808 → 289 |
| 1.1 m | 0 ms | 17 | 6 | 8 | 9 | 705 → 109 |
| 1.1 m | 100 ms | 17 | 6 | 5 | 12 | 672 → 63 |

- best sequence falls in 0/120 states
- hands tucked in 7 of the avoided cases
- rollouts used: median 240
