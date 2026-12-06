"""Record measurement streams for shadow-mode detection, all controllers on the same physical model
(harness G1 + Dex3, CPU MuJoCo). Detectors and sensor faults are then replayed offline on identical
streams (scripts/shadow_eval.py).

  --kind clean       ordinary operation: walkers 30 s episodes with abrupt but valid command changes
                     (every 2-6 s; Dex3 also changes hand targets); SuperMimic tracks each LAFAN1 clip
                     for 60 s (includes landings and deliberate ground contact in fall-and-get-up)
  --kind disturbed   the S0 disturbances (20 / 35 N s shoves, 60 / 120 N 2 s pushes, at the torso
                     centre of mass) from 4 directions at 4 onset times, 4 s recorded after onset

Per episode (npz in --out): per physics step t, qpos (robot), qvel (robot), qfrc_actuator (robot)
as measured quantities; per control step the applied joint targets; the gains in force; the
command schedule; the true applied force (scoring only, never a detector input); non-foot ground
contact and fall labels.
"""
import argparse
import itertools
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from hsafe import s0  # noqa: E402
from hsafe.controllers import model_gains  # noqa: E402
from hsafe.sim import G1Sim  # noqa: E402
from hsafe.walker import SUMO_POLICY, OnnxWalker  # noqa: E402

CMDS = [(0.0, 0.0, 0.0), (0.4, 0.0, 0.0), (0.8, 0.0, 0.0), (0.0, 0.3, 0.0), (0.4, 0.0, 0.5), (-0.3, 0.0, 0.0), (0.6, 0.0, -0.4)]
HANDS = [np.array([0.275, 0.175, 0.2, 0.275, -0.175, 0.2]), np.array([0.35, 0.25, 0.35, 0.35, -0.25, 0.35]),
         np.array([0.2, 0.05, 0.05, 0.2, -0.05, 0.05])]
SM_CLIPS = ["walk1_subject1", "run1_subject2", "dance1_subject1", "jumps1_subject1"]
DIRS = {"left": math.pi / 2, "right": -math.pi / 2, "front": 0.0, "back": math.pi}
ONSETS = (3.0, 4.1, 5.3, 6.7)


def make_sim(controller: str):
  if controller == "sumo":
    w = OnnxWalker(SUMO_POLICY)
    w.scene = "g1dex3_flat"                       # same physical model as the others (embodiment shift for SUMO)
  else:
    w = OnnxWalker(s0.WALKER_ONNX)
  return G1Sim(w, scene_edit=s0.scene_edit(s0.Layout("empty"), np.zeros(2), 0.0))


class Recorder:
  def __init__(self, sim):
    self.sim, self.t, self.qpos, self.qvel, self.tau, self.F = sim, [], [], [], [], []
    self.nq, self.nv = 36, 35
    self.targets, self.ground_other = [], []

  def __call__(self, sim):                          # substep hook
    d = sim.d
    self.t.append(d.time)
    self.qpos.append(d.qpos[:self.nq].astype(np.float32))
    self.qvel.append(d.qvel[:self.nv].astype(np.float32))
    self.tau.append(d.qfrc_actuator[:self.nv].astype(np.float32))
    f = np.zeros(3)
    for p in sim.pushes:
      if p.active(d.time):
        f += p.force_at(d.time)
    self.F.append(f.astype(np.float32))

  def tick(self, rec):
    self.targets.append(np.asarray(self.sim._q_applied, np.float32) if self.sim._q_applied is not None else np.zeros(29, np.float32))
    self.ground_other.append(bool([b for b in rec["ground_other"] if "ankle" not in b]))

  def save(self, path, meta):
    np.savez_compressed(path, t=np.array(self.t), qpos=np.array(self.qpos), qvel=np.array(self.qvel), tau=np.array(self.tau),
                        F_true=np.array(self.F), targets=np.array(self.targets), ground_other=np.array(self.ground_other),
                        meta=json.dumps(meta))


def episodes(controller: str, kind: str):
  if kind == "clean":
    if controller == "supermimic":
      return [dict(i=i, clip=i, seconds=60.0) for i in range(40)]
    return [dict(i=i, seed=1000 + i, seconds=30.0) for i in range(240)]
  out = []
  dists = s0.disturbances()
  base = [d for d in dists if d.name.endswith("_left")]           # one of each magnitude; direction below
  for k, (d, (dn, ang), t_on) in enumerate(itertools.product(base, DIRS.items(), ONSETS)):
    e = dict(i=k, dist=d.name.split("_")[0], dist_kind=d.kind, mag=d.mag, dir=dn, ang=ang, t_onset=t_on, seconds=t_on + 4.0, seed=2000 + k)
    if controller == "supermimic":
      e["clip_name"] = SM_CLIPS[k % len(SM_CLIPS)]
    out.append(e)
  return out


def run(controller, ep, kind, out: Path, core=None):
  sim = make_sim(controller)
  rng = np.random.default_rng(ep.get("seed", ep["i"]))
  sim.reset(height=0.79 if controller == "apex" else 0.76)
  ctl = None
  sched = []
  if controller == "supermimic":
    from hsafe.controllers.supermimic import SuperMimicController
    ctl = SuperMimicController(sim, core)
    clip = ep["clip"] if "clip" in ep else core.motion.names.index(ep["clip_name"])
    ctl.start(clip)
    ep["clip_name"] = core.motion.names[clip]
  elif controller == "apex":
    from hsafe.controllers.apex import ApexWalk
    ctl = ApexWalk(sim)
    ctl.start((0.0, 0.0, 0.0), set_pose=True)
  rec = Recorder(sim)
  sim.substep_hooks = [rec]
  gains = model_gains(sim)
  push = None
  if kind == "disturbed":
    q = sim.d.qpos[3:7]
    yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    tb = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
    dist = s0.Disturbance(ep["dist"], ep["dist_kind"], ep["mag"], ep["ang"])
  t_next = 0.0
  n = int(round(ep["seconds"] / sim.ctrl_dt))
  fell = None
  for k in range(n):
    if controller != "supermimic" and sim.t >= t_next:
      cmd = CMDS[rng.integers(len(CMDS))] if (kind == "clean" or sim.t < 1.0) else (0.4, 0.0, 0.0)
      if kind == "disturbed" and k == 0:
        cmd = (0.4, 0.0, 0.0)
      if controller == "apex":
        ctl.command = np.array(cmd, float)
        ctl.heading = None if cmd[2] != 0 else (ctl.heading if ctl.heading is not None else ctl._yaw())
      else:
        sim.command(cmd)
        if controller == "dex3" and kind == "clean":
          sim.exec.hands = HANDS[rng.integers(len(HANDS))]
      sched.append((round(sim.t, 3), list(cmd)))
      t_next = sim.t + (rng.uniform(2.0, 6.0) if kind == "clean" else 1e9)
    if kind == "disturbed" and push is None and sim.t >= ep["t_onset"]:
      q = sim.d.qpos[3:7]
      yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
      push = dist.make(sim.t, yaw, tuple(sim.m.body_ipos[tb]))
      sim.pushes.append(push)
    r = sim.step()
    rec.tick(r)
    fell = fell or sim.fallen(r)
    if controller == "supermimic" and ctl.terminated and fell:
      break
  meta = dict(controller=controller, kind=kind, **{k: v for k, v in ep.items() if k != "ang"}, ang=ep.get("ang"),
              fell=fell or "", fall_t=None, commands=sched, gains=gains, dt=sim.m.opt.timestep,
              ctrl_dt=sim.ctrl_dt, push_t0=None if push is None else push.t0,
              sm_terminated=None if controller != "supermimic" else ctl.terminated,
              sm_norm_return=None if controller != "supermimic" else ctl.norm_return())
  rec.save(out / f"{controller}_{kind}_{ep['i']:04d}.npz", meta)
  return meta


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--controller", required=True, choices=("dex3", "sumo", "apex", "supermimic"))
  ap.add_argument("--kind", required=True, choices=("clean", "disturbed"))
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--out", default=str(Path.home() / "orcd/scratch/hsafe_streams"))
  ap.add_argument("--limit", type=int, default=0)
  a = ap.parse_args()
  out = Path(a.out) / a.controller
  out.mkdir(parents=True, exist_ok=True)
  core = None
  if a.controller == "supermimic":
    from hsafe.controllers.supermimic import NativeRunner
    core = NativeRunner()
  eps = episodes(a.controller, a.kind)[a.shard::a.nshards]
  if a.limit:
    eps = eps[:a.limit]
  t0 = time.time()
  for ep in eps:
    m = run(a.controller, ep, a.kind, out, core)
  print(f"{a.controller} {a.kind} shard {a.shard}: {len(eps)} episodes in {time.time() - t0:.0f} s")


if __name__ == "__main__":
  main()
