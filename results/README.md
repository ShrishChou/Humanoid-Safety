# Results, by effort

Each folder is one effort. It holds a README (the question, what was run, what we learned, and where the videos are) and one subfolder per experiment. Videos live in `videos/` subfolders. They are kept locally and are not in git, because of their size.

| stage | question | headline |
|---|---|---|
| [1_walker_baselines](1_walker_baselines/) | How well does each candidate walker walk and absorb pushes and slips? | The torso-load walker (G1-Force-Movement) is the most push-robust. calm-r3 is the best smooth variant. |
| [2_person_avoidance](2_person_avoidance/) | After a push, can changing the walker's command, or retraining it, avoid hitting a nearby person? | Commands soften contact (3–10× less force) but rarely avoid it. The learned supervisor matches the oracle on the 0.8 m benchmark. |
| [3_furnished_scenes](3_furnished_scenes/) | What happens in realistic rooms: house, factory, school, sidewalk? | 36 scene variants. The supervisor cuts hard person hits by 28%. Falls at the curb and objects shoved into people remain. |
| [4_smooth_motion](4_smooth_motion/) | Can we make recovery less violent? | Clipping or filtering a trained walker makes it worse. Trained-in smoothness (calm-r3) works. |
| [5_safe_control_system](5_safe_control_system/) | A compliant, force-aware humanoid that senses what pushes it and uses nearby supports safely. | Force estimation works (Phase 1). The compliance-trained walkers (C1–C3) cut falls and person hits, but pin every limb's stiffness at the floor and no longer walk. |
| [6_safety_layer](6_safety_layer/) | **Current stage:** a policy-agnostic safety layer under any task policy (`docs/SAFETY_LAYER.md`). From identical states: who hits a person, could it have been avoided, does an L0 filter help? | Most harmful contact was avoidable (26% of person states) and is caused by legs or shoved objects, not arms. Soft whole-body absorption avoided 91% of those cases; command switching and arm filtering did not. First capability (yield and resume): under a shove, a brief stop triggered by the force estimator (~40 ms) raises the pass rate from 76% to 84% and lowers harmful person contact from 41% to 25%, with no extra falls, and the robot keeps walking. It hurts under sustained pushes. Softening an untrained walker makes it fall. |

`_path_map.txt` maps the old flat folder names (`m1`, `m3_reach`, `e1_sumo`, …) to the new locations.
