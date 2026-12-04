# 2. Person avoidance after a push

**Question.** A robot is pushed while a person stands beside its path. Can it avoid hitting them by changing the walker's command (a supervisor), or does the walker itself need retraining?

| experiment | folder | result |
|---|---|---|
| E1: try 7–10 constant commands from 48 pushed states, person at 0.5–2 m | `e1_redirection/<walker>/` | Commands rescue nearly all falls, but avoid the person in only 6–10 of 48 states at 0.8–1.1 m. |
| E2: best command *sequence* (cross-entropy search) | `e2_sequence_search/torso_load/` | Avoids contact in 7/43 (0.8 m) and 6/17 (1.1 m) states, but cuts peak force 3–10×. |
| Walker A: person-aware fine-tune vs walker B (oracle supervisor) | `e1_redirection/person_aware*/COMPARE_AB.md` | A softens contact but does not avoid it. B is better. |
| S1: learned supervisor (ensemble outcome model) | `supervisor/` | E1 at 0.8 m: harmful contacts 32 → 21, the same as the oracle. Held-out states: 42 → 37 (oracle 21). |

**Takeaway.** Command-level supervision is a mitigation layer: softer contact, not avoidance. Avoidance needs new motor behaviour, which is why stage 5 exists.

**Videos.** None in this stage; the person-in-scene videos are in stage 3.
