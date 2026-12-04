# Results, by effort

Each folder is one effort. It holds a README (the question, what was run, what we learned, and where the videos are) and one subfolder per experiment. Videos live in `videos/` subfolders. They are kept locally and are not in git, because of their size.

| stage | question | headline |
|---|---|---|
| [1_walker_baselines](1_walker_baselines/) | How well does each candidate walker walk and absorb pushes and slips? | The torso-load walker (G1-Force-Movement) is the most push-robust. calm-r3 is the best smooth variant. |
| [2_person_avoidance](2_person_avoidance/) | After a push, can changing the walker's command, or retraining it, avoid hitting a nearby person? | Commands soften contact (3–10× less force) but rarely avoid it. The learned supervisor matches the oracle on the 0.8 m benchmark. |
| [3_furnished_scenes](3_furnished_scenes/) | What happens in realistic rooms: house, factory, school, sidewalk? | 36 scene variants. The supervisor cuts hard person hits by 28%. Falls at the curb and objects shoved into people remain. |
| [4_smooth_motion](4_smooth_motion/) | Can we make recovery less violent? | Clipping or filtering a trained walker makes it worse. Trained-in smoothness (calm-r3) works. |
| [5_safe_control_system](5_safe_control_system/) | **Current stage:** a compliant, force-aware humanoid that senses what pushes it and uses nearby supports safely. | Phases 0–3 in progress. |

`_path_map.txt` maps the old flat folder names (`m1`, `m3_reach`, `e1_sumo`, …) to the new locations.
