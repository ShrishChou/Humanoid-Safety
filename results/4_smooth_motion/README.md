# 4. Smooth (non-violent) recovery

**Question.** The walker saves itself with fast, flailing motions. Can we constrain that?

`filters_and_calm_walkers/` contains:

- **J1:** filters applied to a trained walker (low-pass, rate limits). These make it *worse*. A 5 rad/s rate limit gives 47/48 falls, and peak spin rises from 2.1 to 5.2 rad/s.
- **Calm walkers** (smoothness trained in):
  - calm_r (×10) and calm_rf (×10 plus an in-loop filter): smooth, but they walk at about 0.25 m/s.
  - calm_r3 (×3): 0.45 m/s, smoother recovery (p99 joint rate 15.8 → 12.2 rad/s), and more recoveries supported by furniture (57 → 75/168 hallway pushes). Chosen as the base for stage 5.

**Videos.** `filters_and_calm_walkers/videos/` has 4 side-by-side clips (original | calm-r | calm-rf) of the same push: two in the hallway, one in the classroom, one in the workcell.
