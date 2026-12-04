"""Phase 1 data: walking G1 + labelled external disturbances, with online model-based observers.

Each episode: stand, then walk with random maneuvers (speed steps, turns, hand-target changes; these
are the negatives for false alarms), and one disturbance of a random type at 2-4 s:
  0 none        clean maneuvers only
  1 impulse     0.03-0.2 s, 5-40 N s, chest / pelvis / shoulder height, any horizontal direction
  2 sustained   ramp-hold-ramp, 1-3 s hold, 15-120 N, chest or pelvis
  3 hand_load   ramp-hold on one or both hands, 5-60 N (carry: down; pull: horizontal)
  4 contact     a fixed desk/wall the robot walks into (its own contact with the environment)
  5 slip        a low-friction floor patch underfoot (mu 0.03-0.15)
Signals recorded at 100 Hz are what a G1 measures, with a noise model (nominal): joint torque from
motor current (per-joint gain error +-5 %, noise 0.3 N m), joint velocity noise 0.02 rad/s, base
velocity estimate noise 0.03 m/s, gyro noise 0.01 rad/s. Momentum observers run at the physics rate
(200 Hz) on: clean signals (K=60), nominal noise (K=30/60/120), 2x noise (K=60), and nominal noise
with a model mismatch (observer model's torso +10 % mass, unmodeled joint friction in the robot).
Labels: true external force per body group (pelvis, chest/torso, left arm, right arm, legs), the
active disturbance type, event times, and fall time.

    uv run python scripts/p1_dataset.py --walker <onnx> --shard 0 --nshards 64 --n 50 --out <dir>
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco
import numpy as np

from hsafe.observer import CANDIDATES, AccelInverseDynamics, Measurement, MomentumObserver, ObserverV2
from hsafe.sim import G1Sim, ProfiledForce, Push
from hsafe.walker import OnnxWalker

TYPES = ("none", "impulse", "sustained", "hand_load", "contact", "slip")
TYPE_P = (0.2, 0.3, 0.2, 0.1, 0.1, 0.1)
GROUPS = ("pelvis", "torso", "left_arm", "right_arm", "legs")
CAND = tuple(CANDIDATES)
OBSERVERS = ("clean_k60", "nom_k30", "nom_k60", "nom_k120", "noise2_k60", "white_k60", "mismatch_k60",
             "acc_nom_20hz", "acc_nom_8hz", "acc_noise2_20hz", "v2_nom", "v2_nom_nogate", "v2_noise2",
             "v2_mismatch")


def group_of(name: str) -> str | None:
  n = name.replace("robot/", "")
  if n.startswith("pelvis"):
    return "pelvis"
  if n.startswith(("torso", "waist", "imu")):
    return "torso"
  for side in ("left", "right"):
    if n.startswith(f"{side}_") and any(k in n for k in ("shoulder", "elbow", "wrist", "hand", "rubber")):
      return f"{side}_arm"
  if any(k in n for k in ("hip", "knee", "ankle")):
    return "legs"
  return None


def scene(spec: mujoco.MjSpec) -> None:
  """Mocap obstacle (desk or wall) and slip patch, parked far away until used."""
  for name, size in (("obstacle", (0.4, 0.6, 0.375)), ("slip_patch", (0.5, 0.6, 0.003))):
    b = spec.worldbody.add_body(name=name, mocap=True, pos=[0, 60, 0])
    g = b.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, size=list(size), pos=[0, 0, size[2]],
                   rgba=[0.6, 0.45, 0.3, 1] if name == "obstacle" else [0.3, 0.5, 0.9, 1])
    if name == "slip_patch":
      g.priority = 2
      g.friction = [0.08, 0.005, 0.0001]


class Noise:
  """G1-like measurement noise. Base velocity (state-estimator output): colored drift (OU process,
  sigma base_v, time constant 0.5 s) + small white part; or pure white (`white=True`, stress test).
  Joint velocity white 0.02 rad/s, joint torque gain error +-5 % and white 0.3 N m, gyro 0.01 rad/s,
  accelerometer white 0.05 m/s^2 + constant bias 0.02 m/s^2. All scaled by `scale`."""

  def __init__(self, rng, nv, scale: float, base_v=0.03, jv=0.02, tau=0.3, gain=0.05, gyro=0.01,
               white: bool = False, h: float = 0.005):
    self.rng, self.s, self.white, self.h = rng, scale, white, h
    self.g = 1 + rng.uniform(-gain, gain, nv) * scale
    self.base_v, self.jv, self.tau, self.gyro = base_v * scale, jv * scale, tau * scale, gyro * scale
    self.ou = np.zeros(3)
    self.acc_bias = rng.normal(0, 0.02 * scale, 3)

  def acc(self, a):
    return a + self.acc_bias + (self.rng.normal(0, 0.05 * self.s, 3) if self.s > 0 else 0.0)

  def __call__(self, qpos, qvel, tau):
    qv = qvel.copy()
    if self.s > 0:
      if self.white:
        qv[:3] += self.rng.normal(0, self.base_v, 3)
      else:
        th = self.h / 0.5
        self.ou += -th * self.ou + self.base_v * np.sqrt(2 * th) * self.rng.normal(size=3)
        qv[:3] += self.ou + self.rng.normal(0, 0.1 * self.base_v, 3)
      qv[3:6] += self.rng.normal(0, self.gyro, 3)
      qv[6:] += self.rng.normal(0, self.jv, qv.size - 6)
      t = tau * self.g + self.rng.normal(0, self.tau, tau.size)
      t[:6] = 0
    else:
      t = tau.copy()
    return Measurement(qpos.copy(), qv, t)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--n", type=int, default=50)
  ap.add_argument("--seconds", type=float, default=6.0)
  ap.add_argument("--out", required=True)
  ap.add_argument("--seed-offset", type=int, default=0)
  a = ap.parse_args()
  rng = np.random.default_rng(a.seed_offset + a.shard)
  walker = OnnxWalker(Path(a.walker))
  sim = G1Sim(walker, scene_edit=scene)
  m, d = sim.m, sim.d
  obst_g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obstacle")
  patch_g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "slip_patch")
  obst_mid = m.body_mocapid[m.geom_bodyid[obst_g]]
  patch_mid = m.body_mocapid[m.geom_bodyid[patch_g]]
  body_group = np.array([GROUPS.index(g) if (g := group_of(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""))
                         else -1 for b in range(m.nbody)])
  robot_b = sim.robot_bodies
  # observer models: nominal and mismatched (torso +10 % mass)
  import copy
  m_obs = copy.deepcopy(m)            # observer's nominal model: no joint friction (the robot has some)
  m_obs.dof_frictionloss[:] = 0
  m_mis = copy.deepcopy(m_obs)
  tb = mujoco.mj_name2id(m_mis, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
  m_mis.body_mass[tb] *= 1.10
  m_mis.body_inertia[tb] *= 1.10
  joint_dofs = np.arange(6, m.nv)
  out = {k: [] for k in ("X", "F", "Fobs", "Cobs", "R", "type", "t", "fall_t", "meta")}
  t_start = time.time()
  for ep in range(a.n):
    typ = int(rng.choice(len(TYPES), p=TYPE_P))
    sim.reset()
    d.mocap_pos[obst_mid] = [0, 60, 0]
    d.mocap_pos[patch_mid] = [0, 60, 0]
    m.dof_frictionloss[joint_dofs] = rng.uniform(0.0, 0.3)       # unmodeled joint friction (N m)
    mujoco.mj_forward(m, d)
    sim.run(1.0, stop_on_fall=False)
    speed = float(rng.choice([0.0, 0.2, 0.4, 0.6, 0.8]))
    sim.command((speed, 0.0, 0.0))
    onset = float(rng.uniform(2.0, 4.0))
    t0 = sim.t
    meta = {"type": typ, "speed": speed, "onset": onset}
    if typ == 1:
      dur = float(rng.uniform(0.03, 0.2))
      J = float(rng.uniform(5, 40))
      ang = rng.uniform(-np.pi, np.pi)
      body, off = [("torso_link", (0, 0, 0.25)), ("pelvis", (0, 0, 0)), ("torso_link", (0, 0, 0.35))][rng.integers(3)]
      F = J / dur
      sim.pushes.append(Push(t0 + onset, dur, (F * np.cos(ang), F * np.sin(ang), rng.uniform(-0.1, 0.1) * F),
                             body, off))
      meta.update(dur=dur, impulse=J, body=body)
    elif typ == 2:
      hold = float(rng.uniform(1.0, 3.0))
      mag = float(rng.uniform(15, 120))
      ang = rng.uniform(-np.pi, np.pi)
      body, off = [("torso_link", (0, 0, 0.25)), ("pelvis", (0, 0, 0))][rng.integers(2)]
      sim.pushes.append(ProfiledForce(t0 + onset, hold, (mag * np.cos(ang), mag * np.sin(ang), 0.0), body, off,
                                      ramp=float(rng.uniform(0.1, 0.5))))
      meta.update(dur=hold, mag=mag, body=body)
    elif typ == 3:
      hold = float(rng.uniform(1.0, 3.0))
      mag = float(rng.uniform(5, 60))
      kind = rng.integers(2)
      direc = np.array([0, 0, -1.0]) if kind == 0 else np.r_[rng.normal(size=2), 0]
      direc /= np.linalg.norm(direc)
      sides = [("left",), ("right",), ("left", "right")][rng.integers(3)]
      for sd in sides:
        sim.pushes.append(ProfiledForce(t0 + onset, hold, tuple(mag * direc), f"{sd}_wrist_yaw_link", (0.1, 0, 0),
                                        ramp=float(rng.uniform(0.1, 0.4))))
      meta.update(dur=hold, mag=mag, sides=len(sides))
    elif typ == 4:
      # desk ahead: the robot reaches it around the onset time (walks into it)
      yaw = np.arctan2(2 * (d.qpos[3] * d.qpos[6] + d.qpos[4] * d.qpos[5]), 1 - 2 * (d.qpos[5] ** 2 + d.qpos[6] ** 2))
      sim.command((max(speed, 0.4), 0.0, 0.0))
      dist = max(speed, 0.4) * 0.55 * onset + 0.35
      lat = float(rng.uniform(-0.3, 0.3))
      p = d.qpos[:2] + dist * np.array([np.cos(yaw), np.sin(yaw)]) + lat * np.array([-np.sin(yaw), np.cos(yaw)])
      d.mocap_pos[obst_mid] = [p[0], p[1], 0.0]
      d.mocap_quat[obst_mid] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
      meta.update(dist=dist, lat=lat)
    elif typ == 5:
      yaw = np.arctan2(2 * (d.qpos[3] * d.qpos[6] + d.qpos[4] * d.qpos[5]), 1 - 2 * (d.qpos[5] ** 2 + d.qpos[6] ** 2))
      v = max(speed, 0.4)
      sim.command((v, 0.0, 0.0))
      p = d.qpos[:2] + (v * 0.55 * onset + 0.3) * np.array([np.cos(yaw), np.sin(yaw)])
      d.mocap_pos[patch_mid] = [p[0], p[1], 0.0]
      d.mocap_quat[patch_mid] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
      mu = float(rng.uniform(0.03, 0.15))
      m.geom_friction[patch_g, 0] = mu
      meta.update(mu=mu)
    mujoco.mj_forward(m, d)
    obs = {"clean_k60": (MomentumObserver(m_obs, 60.0), Noise(rng, m.nv, 0.0)),
           "nom_k30": (MomentumObserver(m_obs, 30.0), Noise(rng, m.nv, 1.0)),
           "nom_k60": (MomentumObserver(m_obs, 60.0), Noise(rng, m.nv, 1.0)),
           "nom_k120": (MomentumObserver(m_obs, 120.0), Noise(rng, m.nv, 1.0)),
           "noise2_k60": (MomentumObserver(m_obs, 60.0), Noise(rng, m.nv, 2.0)),
           "white_k60": (MomentumObserver(m_obs, 60.0), Noise(rng, m.nv, 1.0, white=True)),
           "mismatch_k60": (MomentumObserver(m_mis, 60.0), Noise(rng, m.nv, 1.0)),
           "acc_nom_20hz": (AccelInverseDynamics(m_obs, cutoff_hz=20.0), Noise(rng, m.nv, 1.0)),
           "acc_nom_8hz": (AccelInverseDynamics(m_obs, cutoff_hz=8.0), Noise(rng, m.nv, 1.0)),
           "acc_noise2_20hz": (AccelInverseDynamics(m_obs, cutoff_hz=20.0), Noise(rng, m.nv, 2.0)),
           "v2_nom": (ObserverV2(m_obs), Noise(rng, m.nv, 1.0)),
           "v2_nom_nogate": (ObserverV2(m_obs, gate=False), Noise(rng, m.nv, 1.0)),
           "v2_noise2": (ObserverV2(m_obs), Noise(rng, m.nv, 2.0)),
           "v2_mismatch": (ObserverV2(m_mis), Noise(rng, m.nv, 1.0))}
    rows = {k: [] for k in out if k not in ("fall_t", "meta")}
    nom_noise = obs["nom_k60"][1]
    maneuver_t = t0 + float(rng.uniform(0.5, 1.5))
    f6 = np.zeros(6)
    tick = [0]

    def hook(s):
      tick[0] += 1
      acc_true = s.d.sensor("robot/imu_lin_acc").data
      for k, (ob, nz) in obs.items():
        if isinstance(ob, AccelInverseDynamics):
          ob.update(nz(s.d.qpos, s.d.qvel, s.d.qfrc_actuator), nz.acc(acc_true))
        else:
          ob.update(nz(s.d.qpos, s.d.qvel, s.d.qfrc_actuator))
      if tick[0] % 2:
        return
      # labels: applied forces + robot-object contact forces, per body group (world frame)
      F = np.zeros((len(GROUPS), 3))
      slipping = False
      for b in range(m.nbody):
        if body_group[b] >= 0 and s.d.xfrc_applied[b, :3].any():
          F[body_group[b]] += s.d.xfrc_applied[b, :3]
      for i in range(s.d.ncon):
        c = s.d.contact[i]
        if patch_g in (c.geom1, c.geom2):
          slipping = True
        if obst_g in (c.geom1, c.geom2):
          rg = c.geom2 if c.geom1 == obst_g else c.geom1
          b = m.geom_bodyid[rg]
          if body_group[b] >= 0:
            mujoco.mj_contactForce(m, s.d, i, f6)
            fw = c.frame.reshape(3, 3).T @ f6[:3]          # contact frame -> world (force on geom2)
            F[body_group[b]] += fw if rg == c.geom2 else -fw
      Fo, Co = [], []
      for k in OBSERVERS:
        ob = obs[k][0]
        cand, f, _ = ob.isolate(ob.r)
        Fo.append(f)
        Co.append(-1 if cand is None else CAND.index(cand))
      # learned-model inputs (nominal noise), robot frame quantities as on hardware
      meas = nom_noise(s.d.qpos, s.d.qvel, s.d.qfrc_actuator)
      gyro = meas.qvel[3:6]
      acc = nom_noise.acc(s.d.sensor("robot/imu_lin_acc").data.copy())
      x = np.r_[meas.qpos[7:], meas.qvel[6:], meas.tau[6:], gyro, acc, s.io.projected_gravity(s.d),
                s.exec.twist, meas.qvel[:3]]
      rows["X"].append(x.astype(np.float32))
      rows["F"].append(F.astype(np.float32))
      rows["Fobs"].append(np.array(Fo, np.float32))
      rows["Cobs"].append(np.array(Co, np.int8))
      rows["R"].append(obs["nom_k60"][0].r.astype(np.float32))
      rows["t"].append(np.float32(s.d.time - t0))
      active = any(p.active(s.d.time) for p in s.pushes) or (typ == 4 and F.any()) or (typ == 5 and slipping)
      rows["type"].append(np.int8(typ if active else 0))
    sim.substep_hooks = [hook]
    fall_t = np.nan
    n_ticks = int(round(a.seconds / sim.ctrl_dt))
    for k in range(n_ticks):
      if sim.t > maneuver_t:                     # maneuvers: speed / turn / hand changes (negatives)
        maneuver_t = sim.t + float(rng.uniform(0.8, 2.0))
        if typ not in (4, 5):
          sim.command((float(rng.choice([0.0, 0.2, 0.4, 0.6, 0.8])), 0.0, float(rng.uniform(-0.4, 0.4))))
        if walker.uses_hands:
          sim.exec.hands = np.array([rng.uniform(0.2, 0.35), rng.uniform(0.0, 0.3), rng.uniform(0.05, 0.35),
                                     rng.uniform(0.2, 0.35), -rng.uniform(0.0, 0.3), rng.uniform(0.05, 0.35)])
      rec = sim.step()
      if sim.fallen(rec) and np.isnan(fall_t):
        fall_t = sim.t - t0
      if not np.isnan(fall_t) and sim.t - t0 > fall_t + 0.3:
        break
    for k_, v in rows.items():
      out[k_].append(np.array(v))
    out["fall_t"].append(fall_t)
    out["meta"].append(meta)
    sim.pushes = []
    m.geom_friction[patch_g, 0] = 0.08
    if ep % 5 == 0:
      print(f"[{time.time() - t_start:6.1f}s] ep {ep} type {TYPES[typ]} rows {len(rows['t'])} fall {fall_t}", flush=True)
  o = Path(a.out)
  o.mkdir(parents=True, exist_ok=True)
  lens = np.array([len(x) for x in out["t"]])
  np.savez_compressed(o / f"shard{a.shard:03d}of{a.nshards:03d}.npz",
                      lens=lens, **{k: np.concatenate(out[k]) for k in ("X", "F", "Fobs", "Cobs", "R", "type", "t")},
                      fall_t=np.array(out["fall_t"]), meta=np.array([str(x) for x in out["meta"]]),
                      observers=np.array(OBSERVERS), groups=np.array(GROUPS), candidates=np.array(CAND))
  print(f"wrote {a.n} episodes, {lens.sum()} rows in {time.time() - t_start:.0f}s")


if __name__ == "__main__":
  main()
