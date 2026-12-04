"""E2: ceiling of command-level steering. Can *any* sequence of walker commands avoid the person?

E1 tried one constant command per branch. Here, for every E1 state where the nominal command touched
the person (or fell) with the person at L, a cross-entropy search looks for a piecewise-constant
twist sequence that the walker accepts: 4 segments starting `delay` after push onset (3 x 0.3 s,
then the 4th held to the end of the horizon), each (vx, vy, wz) inside the walker's training command
ranges, plus one hand choice for the whole sequence (nominal targets, or tucked low and close).

Cost (lower is better), lexicographic in practice:
  1000 * fell + contact * (100 + peak_N / 10) + 2 * |final lateral offset| + |final heading change| / 30 deg

If the best sequence still touches the person in most states, a command-selecting supervisor cannot
deliver person-aware recovery and the motor policy itself must change (the user's decision table).

    uv run python scripts/e2_sequence_search.py --walker <onnx> --e1 results/2_person_avoidance/e1_redirection/torso_load \\
        --shard 0 --nshards 12 --out results/2_person_avoidance/e2_sequence_search/torso_load
"""

from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path

import numpy as np

from hsafe import manifest
from hsafe.redirect import HANDS_TUCK, PersonProxy, _heading_frame, branch, command_set
from hsafe.sim import G1Sim, Push
from hsafe.walker import OnnxWalker

SPEED, AHEAD, HORIZON = 0.6, 0.4, 3.0          # identical to E1
SEG_TICKS = 15                                  # 0.3 s per segment
NSEG = 4
LO = np.array([-1.0, -1.0, -0.5])               # training ranges of the G1-Force-Movement twist command
HI = np.array([1.0, 1.0, 0.5])
POP, ITERS, ELITE = 48, 5, 8
HANDS_NOMINAL = (0.275, 0.175, 0.2, 0.275, -0.175, 0.2)   # Executor default
DIM = NSEG * 3 + 1                              # last entry > 0 means hands tucked
XLO = np.append(np.tile(LO, NSEG), -1.0)
XHI = np.append(np.tile(HI, NSEG), 1.0)


def cost(r: dict) -> float:
  return (1000.0 * r["fell"] + (100.0 + r["person_peak_N"] / 10.0) * r["person_contact"]
          + 2.0 * abs(r["final_lateral"]) + abs(r["final_dyaw_deg"]) / 30.0)


def schedule(x: np.ndarray, delay: int) -> list:
  segs = np.clip(x[:-1].reshape(NSEG, 3), LO, HI)
  hands = HANDS_TUCK if x[-1] > 0 else HANDS_NOMINAL
  return [(delay + i * SEG_TICKS, (tuple(float(v) for v in seg), hands)) for i, seg in enumerate(segs)]


def problems(e1: Path) -> list[tuple]:
  """(side, impulse, onset_k, L, delay) where the nominal command touched or fell, plus E1's best."""
  rows = [r for p in sorted((e1 / "shards").glob("*.csv")) for r in csv.DictReader(p.open())]
  out = []
  for r in rows:
    if r["cmd"] == "nominal" and r["person"] in ("0.8", "1.1") and \
       (r["person_contact"] == "True" or r["fell"] == "True"):
      key = (int(r["side"]), int(r["impulse"]), int(r["onset_k"]), r["person"], int(r["delay"]))
      alts = [a for a in rows if (int(a["side"]), int(a["impulse"]), int(a["onset_k"]), a["person"],
                                  int(a["delay"])) == key]
      e1_ok = any(a["fell"] == "False" and a["person_contact"] == "False" for a in alts)
      out.append(key + (e1_ok,))
  return sorted(out)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--e1", required=True, help="E1 results of the same walker")
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", required=True)
  ap.add_argument("--quick", action="store_true")
  a = ap.parse_args()
  walker = OnnxWalker(Path(a.walker))
  sim = G1Sim(walker, scene_edit=PersonProxy().add_to)
  sim.run(1.5)
  sim.command((SPEED, 0, 0))
  sim.run(3.0)
  base = sim.snapshot()
  probs = problems(Path(a.e1))[a.shard::a.nshards]
  if a.quick:
    probs = probs[:1]
  pop, iters = (12, 2) if a.quick else (POP, ITERS)
  rows, t0 = [], time.time()
  for side, imp, k, L, delay, e1_ok in probs:
    rng = np.random.default_rng([side + 1, imp, k, int(float(L) * 10), delay])
    sim.restore(base)
    for _ in range(k):
      sim.step()
    snap = sim.snapshot()
    frame = _heading_frame(sim)
    yaw, R, p0 = frame
    F = imp / 0.1
    push = Push(sim.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0),
                "torso_link", (0.0, 0.0, 0.25))
    xy = tuple(p0 + R @ np.array([AHEAD, side * float(L)]))

    def evaluate(x):
      return branch(sim, snap, push, side, None, delay, xy, HORIZON, frame, schedule=schedule(x, delay))

    # seeds: E1's constant commands (with and without tucked hands), clipped to the training ranges
    seeds = []
    for c in command_set(SPEED, side, hands=True).values():
      tw, tuck = (c[0], c[1] == HANDS_TUCK) if len(c) == 2 else (c, False)
      seeds.append(np.append(np.tile(np.clip(np.asarray(tw, float), LO, HI), NSEG), 0.5 if tuck else -0.5))
    mean = np.append(np.tile([SPEED, 0.0, 0.0], NSEG), 0.0)
    std = np.append(np.tile((HI - LO) / 2, NSEG), 1.0)
    best, best_r, n = None, None, 0
    for it in range(iters):
      xs = seeds if it == 0 else []
      xs = xs + [np.clip(mean + std * rng.standard_normal(DIM), XLO, XHI)
                 for _ in range(pop - len(xs))]
      scored = []
      for x in xs:
        r = evaluate(x)
        n += 1
        scored.append((cost(r), x, r))
      scored.sort(key=lambda s: s[0])
      if best is None or scored[0][0] < best:
        best, best_x, best_r = scored[0]
      el = np.array([s[1] for s in scored[:ELITE]])
      mean, std = el.mean(0), np.maximum(el.std(0), 0.05)
      if not best_r["fell"] and not best_r["person_contact"] and it >= 1:
        break                                      # found a safe sequence; stop early
    rows.append({"side": side, "impulse": imp, "onset_k": k, "person": L, "delay": delay,
                 "e1_constant_ok": e1_ok, "rollouts": n, "best_cost": best,
                 "best_schedule": json.dumps([[t, list(c[0])] for t, c in schedule(best_x, delay)]),
                 "best_hands_tucked": bool(best_x[-1] > 0),
                 **{f"best_{key}": v for key, v in best_r.items()}})
    print(f"[{time.time() - t0:6.1f}s] side={side:+d} imp={imp} onset={k} L={L} delay={delay}: "
          f"e1_ok={e1_ok} best: fell={best_r['fell']} contact={best_r['person_contact']} "
          f"peak={best_r['person_peak_N']:.0f}N lat={best_r['final_lateral']:+.2f} ({n} rollouts)", flush=True)
  out = Path(a.out)
  (out / "shards").mkdir(parents=True, exist_ok=True)
  p = out / "shards" / f"shard{a.shard:03d}of{a.nshards:03d}.csv"
  with p.open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
  if a.shard == 0:
    manifest.write(out / "manifest.json", walker, {"seg_ticks": SEG_TICKS, "nseg": NSEG, "lo": LO.tolist(),
                   "hi": HI.tolist(), "pop": POP, "iters": ITERS, "elite": ELITE, "e1": a.e1})
  print(f"wrote {len(rows)} rows to {p}")


if __name__ == "__main__":
  main()
