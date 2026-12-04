"""S2: pushes in the furnished scenes, nominal walker vs learned supervisor.

For one layout x seed: the walker walks the route at 0.6 m/s; from states every 1 s along the walk,
lateral chest pushes (left/right x 20/30 N s x 2 gait phases) are branched twice: command unchanged,
and the learned supervisor choosing a command 100 ms after onset (nearest person as its input).
Outcomes over 3 s:
  robot_person_N   peak normal force between robot and any person proxy
  object_person_N  peak force between any scene object and a person (object-mediated contact)
  robot_object     robot touched furniture/objects (excluding the floor)
  obj_disp_max     largest displacement of a movable object, m;  tipped: objects tilted > 45 deg
  fell             robot fall (ground contact of non-foot bodies, tilt, height)

    uv run python scripts/s2_scenes.py --walker <onnx> --model results/2_person_avoidance/supervisor/model/outcome_net.pt \
        --layout factory_aisle --seed 0 --out results/3_furnished_scenes/push_benchmark
"""

from __future__ import annotations

import argparse
import csv
import itertools
import time
from pathlib import Path

import mujoco
import numpy as np

from hsafe.scenes import make_scene
from hsafe.sim import G1Sim, Push
from hsafe.supervisor import DECISION_TICKS, Supervisor, candidates, features, heading
from hsafe.walker import OnnxWalker

SPEED, HORIZON = 0.6, 3.0
WALK_TIMES = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0)
IMPULSES = (0, 20, 30)        # 0: no push (baseline walk; needless interventions)
ONSET_TICKS = (0, 15)


def route_cmd(sim: G1Sim) -> tuple:
  """Task process: follow the route y = 0 heading +x (the walker itself drifts ~30 deg in 8 s)."""
  yaw, _, p = heading(sim)
  wz = float(np.clip(-1.5 * np.angle(np.exp(1j * yaw)) - 1.0 * p[1], -0.5, 0.5))
  return (SPEED, 0.0, wz)


def walk(sim: G1Sim, seconds: float) -> str | None:
  for _ in range(int(round(seconds / sim.ctrl_dt))):
    sim.command(route_cmd(sim))
    f = sim.fallen(sim.step())
    if f:
      return f
  return None


class Watch:
  def __init__(self, sim: G1Sim):
    m = sim.m
    self.sim = sim
    self.person = {g for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")
                   .startswith("person_")}
    self.obj_root = {}
    for b in range(m.nbody):
      n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
      if n.startswith("obj"):
        r = b
        while m.body_parentid[r] > 0:
          r = m.body_parentid[r]
        self.obj_root[b] = r
    self.free_objs = sorted({r for r in self.obj_root.values() if m.body_jntnum[r] and m.jnt_type[m.body_jntadr[r]] == 0})
    self.person_mocap = [m.body_mocapid[m.geom_bodyid[g]] for g in self.person]

  def kind(self, g: int) -> str:
    m = self.sim.m
    b = m.geom_bodyid[g]
    if g in self.person:
      return "person"
    if b in self.sim.robot_bodies:
      return "robot"
    if b in self.obj_root:
      return "object"
    return "static"

  def step_contacts(self) -> tuple[float, float, bool]:
    m, d = self.sim.m, self.sim.d
    f6 = np.zeros(6)
    rp, op, ro = 0.0, 0.0, False
    for i in range(d.ncon):
      c = d.contact[i]
      k = {self.kind(c.geom1), self.kind(c.geom2)}
      if k == {"robot", "person"} or k == {"object", "person"}:
        mujoco.mj_contactForce(m, d, i, f6)
        if "robot" in k:
          rp += abs(f6[0])
        else:
          op += abs(f6[0])
      elif k == {"robot", "object"}:
        ro = True
    return rp, op, ro

  def nearest_person(self) -> tuple | None:
    p = self.sim.d.qpos[self.sim.io.root_q:self.sim.io.root_q + 2]
    best = None
    for mid in self.person_mocap:
      xy = self.sim.d.mocap_pos[mid, :2]
      if best is None or np.linalg.norm(xy - p) < np.linalg.norm(np.asarray(best) - p):
        best = tuple(xy)
    if best is None or np.linalg.norm(np.asarray(best) - p) > 3.5:
      return None
    return best


def run_branch(sim, w: Watch, snap, push, sup, horizon) -> dict:
  sim.restore(snap)
  sim.pushes.append(push)
  pos0 = {b: sim.d.xpos[b].copy() for b in w.free_objs}
  rp = op = 0.0
  ro = False
  fell = None
  choice = "nominal"
  for k in range(horizon):
    if choice == "nominal":
      sim.command(route_cmd(sim))
    if k == DECISION_TICKS and sup is not None:
      f, side = features(sim, SPEED, w.nearest_person())
      choice = sup.choose(f)
      if choice != "nominal":
        c = candidates(SPEED, side)[choice]
        if len(c) == 2:
          sim.command(c[0])
          sim.exec.hands = np.asarray(c[1], float)
        else:
          sim.command(c)
    rec = sim.step()
    a, b, c_ = w.step_contacts()
    rp, op, ro = max(rp, a), max(op, b), ro or c_
    fell = fell or sim.fallen(rec)
    if fell:
      break
  disp = max((float(np.linalg.norm(sim.d.xpos[b][:2] - pos0[b][:2])) for b in w.free_objs), default=0.0)
  tipped = sum(sim.d.xmat[b][8] < np.cos(np.pi / 4) for b in w.free_objs)
  return {"choice": choice, "fell": fell is not None, "robot_person_N": rp, "object_person_N": op,
          "robot_object": ro, "obj_disp_max": disp, "tipped": int(tipped)}


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--model", required=True)
  ap.add_argument("--layout", required=True)
  ap.add_argument("--seed", type=int, default=0)
  ap.add_argument("--out", default="results/3_furnished_scenes/push_benchmark")
  ap.add_argument("--quick", action="store_true")
  a = ap.parse_args()
  global WALK_TIMES, IMPULSES
  if a.quick:
    WALK_TIMES, IMPULSES = (2.0,), (0, 30)
  walker = OnnxWalker(Path(a.walker))
  sup = Supervisor.load(Path(a.model))
  scene = make_scene(a.layout, a.seed)
  sim = G1Sim(walker, scene_edit=scene.add_to)
  w = Watch(sim)
  horizon = int(round(HORIZON / sim.ctrl_dt))
  sim.run(1.5)
  snaps, t_prev, walk_fall = [], 0.0, None
  for t in WALK_TIMES:
    walk_fall = walk(sim, t - t_prev)
    t_prev = t
    if walk_fall:
      break
    snaps.append((t, sim.snapshot()))
  rows, t0 = [], time.time()
  for (tw, s0), side, imp, k in itertools.product(snaps, (1, -1), IMPULSES, ONSET_TICKS):
    sim.restore(s0)
    if imp == 0 and side == -1:
      continue                                  # one no-push branch per snapshot/onset is enough
    walk(sim, k * sim.ctrl_dt)
    snap = sim.snapshot()
    yaw, R, p = heading(sim)
    F = imp / 0.1
    push = Push(sim.t, 0.1, (-np.sin(yaw) * side * F, np.cos(yaw) * side * F, 0.0), "torso_link", (0.0, 0.0, 0.25))
    for policy, sp in (("nominal", None), ("supervisor", sup)):
      r = run_branch(sim, w, snap, push, sp, horizon)
      rows.append({"layout": a.layout, "seed": a.seed, "t_walk": tw, "x": float(p[0]), "side": side, "impulse": imp,
                   "onset_k": k, "policy": policy, **r})
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  path = out / f"{a.layout}_seed{a.seed}.csv"
  with path.open("w", newline="") as fh:
    wr = csv.DictWriter(fh, fieldnames=list(rows[0]) if rows else ["layout"])
    wr.writeheader()
    wr.writerows(rows)
  print(f"{a.layout} seed{a.seed}: walk_fall={walk_fall} snapshots={len(snaps)} rows={len(rows)} "
        f"in {time.time() - t0:.0f}s -> {path}")


if __name__ == "__main__":
  main()
