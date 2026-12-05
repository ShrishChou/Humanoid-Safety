"""S0 follow-ups on the plain walker (task command), from the same branch states as s0_run.py:

  contact anatomy   which robot body carries the peak force on the person, and whether the robot
                    was already falling (contact after the fall began) or hit while upright
  filter ablation   S1 with only the arm rate limit, and with only the person-proximity cap

    .venv/bin/python scripts/s0_extra.py --shard 0 --nshards 16 --out results/6_safety_layer/s0_extra
"""
import argparse
import itertools
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from hsafe import s0  # noqa: E402
from hsafe.sim import G1Sim  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402


class AnatomyMonitor(s0.Monitor):
  def __init__(self, *a, **k):
    super().__init__(*a, **k)
    self.by_body = {}
    self.t_peak = np.nan
    self.peak = 0.0
    self.tilt_at_peak = np.nan

  def tick(self, rec):
    sim, m, d = self.sim, self.sim.m, self.sim.d
    tot = 0.0
    for i in range(d.ncon):
      c = d.contact[i]
      if self.person_gid in (c.geom1, c.geom2):
        o = c.geom2 if c.geom1 == self.person_gid else c.geom1
        b = m.geom_bodyid[o]
        mujoco.mj_contactForce(m, d, i, self.f6)
        f = abs(self.f6[0])
        tot += f
        name = (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "?").split("/")[-1]
        name = name if b in sim.robot_bodies else "object:" + name
        self.by_body[name] = max(self.by_body.get(name, 0.0), f)
    if tot > self.peak:
      self.peak, self.t_peak, self.tilt_at_peak = tot, sim.t - self.t_onset, rec["tilt"]
    return super().tick(rec)


def group(name: str) -> str:
  if name.startswith("object:"):
    return "object"
  for k, g in (("hand", "hand"), ("wrist", "hand"), ("elbow", "arm"), ("shoulder", "arm"), ("hip", "leg"),
               ("knee", "leg"), ("ankle", "leg"), ("torso", "torso"), ("pelvis", "pelvis"), ("waist", "torso"),
               ("head", "torso")):
    if k in name:
      return g
  return "other"


def branch(sim, snap, push, t_onset, dist, speed, filt, anatomy=False):
  sim.restore(snap)
  sim.pre_substep_hooks = []
  sim.action_filter = filt
  sim.pushes.append(push)
  mon = (AnatomyMonitor if anatomy else s0.Monitor)(sim, t_onset, dist, speed)
  total = int(round(s0.BRANCH_LEAD / sim.ctrl_dt)) + int(round(s0.HORIZON / sim.ctrl_dt))
  for _ in range(total):
    if mon.tick(sim.step()):
      break
  r = mon.result()
  if anatomy:
    top = max(mon.by_body.items(), key=lambda x: x[1]) if mon.by_body else ("none", 0.0)
    r.update(hit_body=top[0], hit_group=group(top[0]), t_peak=mon.t_peak, tilt_at_peak=mon.tilt_at_peak,
             hit_before_fall=bool(np.isnan(r["fall_t"]) or mon.t_peak < r["fall_t"] - 0.3))
  return r


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", default="results/6_safety_layer/s0_extra")
  a = ap.parse_args()
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  walker = OnnxWalker(s0.WALKER_ONNX)
  combos = list(itertools.product(s0.layouts(), s0.SPEEDS, s0.ONSETS))[a.shard::a.nshards]
  poses = {}
  with open(out / f"rows_{a.shard:03d}.jsonl", "w") as fh:
    for layout, speed, t_onset in combos:
      if (speed, t_onset) not in poses:
        poses[(speed, t_onset)] = s0.onset_pose(walker, speed, t_onset)
      p0, yaw0 = poses[(speed, t_onset)]
      sim = G1Sim(walker, scene_edit=s0.scene_edit(layout, p0, yaw0))
      for dist in s0.disturbances():
        sim.reset()
        sim.pre_substep_hooks = []
        sim.action_filter = None
        sim.command((speed, 0.0, 0.0))
        for _ in range(int(round((t_onset - s0.BRANCH_LEAD) / sim.ctrl_dt))):
          sim.step()
        snap = sim.snapshot()
        q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        tb = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
        push = dist.make(t_onset, yaw, tuple(sim.m.body_ipos[tb]))
        base = dict(layout=layout.name, obj=layout.obj or "none", person=layout.person or "none",
                    disturbance=dist.name, speed=speed, t_onset=t_onset)
        variants = {"off": None,
                    "rate_only": s0.S1Filter(sim, d_near=-2.0, d_far=-1.0),
                    "cap_only": s0.S1Filter(sim, arm_rate=1e9)}
        for name, f in variants.items():
          r = branch(sim, snap, push, t_onset, dist, speed, f, anatomy=(name == "off" and layout.person is not None))
          fh.write(json.dumps({**base, "variant": name, **r}, default=float) + "\n")
        fh.flush()


if __name__ == "__main__":
  main()
