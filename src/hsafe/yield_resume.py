"""Yield and resume: a brief change of the walker's response during a disturbance, then normal walking.

From S0's saved states (Dex3 calm walker walking at 0.4 m/s, objects and people present from t = 0),
four branches under the same disturbance:

  walk        ordinary walking (no intervention)
  slow        the task command drops to `v_slow` for the window, then returns to the task speed
  soft        joint stiffness is scaled by `s` (P gain; ctrl = q + s (q* - q)) on `joints` for the
              window, then ramped back to nominal over RAMP s
  slow+soft   both

The window starts at the trigger and ends `hold` s after the disturbance ends:
  oracle      trigger at the known push onset; the disturbance ends when the push ends
  estimator   trigger when the momentum observer (ObserverV2, robot-only model, Phase 1 sensor noise)
              reports |F| >= threshold; the disturbance "ends" at the last tick it still does

A trial passes only if, over HORIZON s after onset, the person never takes more than 140 N, the robot
does not fall or take damage, and it resumes the task: >= MIN_FINAL_SPEED m/s forward (along its onset
heading) over the last second, i.e. 3 s after the longest push has ended. Standing still cannot pass.
Total progress is reported but not required: a 2 s sustained push legitimately displaces the robot
(upright ordinary walking under 60 N: median 0.46 m progress over 5 s, some pushed backward).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from hsafe import s0
from hsafe.model import ASSET_DIR, build_model
from hsafe.observer import Measurement, ObserverV2
from hsafe.sim import G1Sim

HORIZON = 5.0          # s after onset
MIN_FINAL_SPEED = 0.2  # m/s over the last second: half the task speed
RAMP = 0.3             # s to restore nominal stiffness after the window
SPEED = 0.4
LEGS_WAIST = slice(0, 15)   # policy joint order: 12 leg joints, 3 waist joints


@dataclass(frozen=True)
class Intervention:
  kind: str                      # walk | slow | soft | slow+soft
  v_slow: float | None = None
  s: float | None = None
  joints: str = "all"            # all | legs_waist
  hold: float = 0.3
  max_window: float | None = None  # end the window at most this long after the trigger

  @property
  def key(self) -> str:
    if self.kind == "walk":
      return "walk"
    parts = [self.kind]
    if self.v_slow is not None:
      parts.append(f"v{self.v_slow:g}")
    if self.s is not None:
      parts.append(f"s{self.s:g}_{self.joints}")
    parts.append(f"h{self.hold:g}")
    if self.max_window is not None:
      parts.append(f"max{self.max_window:g}")
    return ":".join(parts)


def grid() -> list[Intervention]:
  out = [Intervention("walk")]
  for v in (0.0, 0.2):
    for h in (0.3, 0.8):
      out.append(Intervention("slow", v_slow=v, hold=h))
  for s in (0.3, 0.5, 0.7):
    for j in ("all", "legs_waist"):
      for h in (0.3, 0.8):
        out.append(Intervention("soft", s=s, joints=j, hold=h))
        for v in (0.0, 0.2):
          out.append(Intervention("slow+soft", v_slow=v, s=s, joints=j, hold=h))
  return out


def extra() -> list[Intervention]:
  """Added after the grid. Stopping helped under shoves but hurt under 2 s pushes (the stopped robot
  is shoved for 2 s, then struggles to restart). Telling the two apart from the observer is not
  reliable at 35 N (time above threshold: 35 N s shoves 0.24-0.78 s, 60 N pushes 0.44-0.90 s), so
  instead the slowdown is capped at a fixed brief window from the trigger."""
  return [Intervention("slow", v_slow=0.0, hold=0.8, max_window=w) for w in (0.5, 0.9)]


# ---------------------------------------------------------------------------------------- detector

def state_seed(layout: str, dist: str, t_onset: float) -> int:
  """Deterministic per-state seed for the detector's sensor noise (Python's hash() of strings is
  randomized per process). All branches of a state share it (common random numbers)."""
  import zlib
  return zlib.crc32(f"{layout}|{dist}|{t_onset:.3f}".encode())

_ROBOT_MODEL = None


def robot_model() -> mujoco.MjModel:
  global _ROBOT_MODEL
  if _ROBOT_MODEL is None:
    _ROBOT_MODEL = build_model(scene_dir=ASSET_DIR / "g1dex3_flat")
  return _ROBOT_MODEL


class Noise:
  """Phase 1 G1 sensor-noise model (scripts/p1_dataset.py), scale 1: base-velocity OU drift, joint
  velocity, joint torque gain error and white noise, gyro."""

  def __init__(self, rng, nv, h=0.005, base_v=0.03, jv=0.02, tau=0.3, gain=0.05, gyro=0.01):
    self.rng, self.h = rng, h
    self.g = 1 + rng.uniform(-gain, gain, nv)
    self.base_v, self.jv, self.tau, self.gyro = base_v, jv, tau, gyro
    self.ou = np.zeros(3)

  def __call__(self, qpos, qvel, tau):
    qv = qvel.copy()
    th = self.h / 0.5
    self.ou += -th * self.ou + self.base_v * np.sqrt(2 * th) * self.rng.normal(size=3)
    qv[:3] += self.ou + self.rng.normal(0, 0.1 * self.base_v, 3)
    qv[3:6] += self.rng.normal(0, self.gyro, 3)
    qv[6:] += self.rng.normal(0, self.jv, qv.size - 6)
    t = tau * self.g + self.rng.normal(0, self.tau, tau.size)
    t[:6] = 0
    return Measurement(qpos.copy(), qv, t)


class Detector:
  """Observer v2 on the robot's own coordinates (the scene's first nq_r / nv_r entries)."""

  def __init__(self, sim: G1Sim, threshold: float, seed: int = 0):
    m_r = robot_model()
    assert sim.io.root_q == 0 and sim.io.root_v == 0
    self.nq, self.nv = m_r.nq, m_r.nv
    self.obs = ObserverV2(m_r)
    self.noise = Noise(np.random.default_rng(seed), self.nv)
    self.threshold = threshold
    self.tick = 0
    self.F = np.zeros(3)
    self.fired_at = None
    self.last_fire = None
    self.max_F_before = 0.0      # largest |F| before the first firing (false-alarm margin)

  def __call__(self, sim: G1Sim) -> None:          # substep hook
    d = sim.d
    meas = self.noise(d.qpos[:self.nq], d.qvel[:self.nv], d.qfrc_actuator[:self.nv])
    self.obs.update(meas)
    self.tick += 1
    if self.tick % 2:
      return
    _, f, _ = self.obs.isolate(self.obs.r)
    self.F = f
    n = float(np.linalg.norm(f))
    if n >= self.threshold:
      if self.fired_at is None:
        self.fired_at = sim.t
      self.last_fire = sim.t
    elif self.fired_at is None:
      self.max_F_before = max(self.max_F_before, n)


# ------------------------------------------------------------------------------------------ rollout

class Trial(s0.Monitor):
  """s0.Monitor plus first-harm time, progress along the onset heading and time to resume."""

  def __init__(self, sim, t_onset, dist, speed, heading):
    super().__init__(sim, t_onset, dist, speed)
    self.t_harm = np.nan
    self.u = np.array([math.cos(heading), math.sin(heading)])
    self.track = []                                 # (t, forward coordinate) after onset

  def tick(self, rec):
    stop = super().tick(rec)
    r = self.r
    if np.isnan(self.t_harm) and max(r["person_robot_N"], r["person_object_N"]) > s0.HARM_N:
      self.t_harm = self.sim.t - self.t_onset
    if self.sim.t >= self.t_onset:
      self.track.append((self.sim.t - self.t_onset, float(self.u @ rec["pos"][:2])))
    return stop


def rollout(sim: G1Sim, snap, push, dist: s0.Disturbance, t_onset: float, yaw: float, iv: Intervention,
            trigger: str = "oracle", threshold: float = 35.0, seed: int = 0, on_tick=None) -> dict:
  sim.restore(snap)
  sim.pre_substep_hooks = []
  sim.substep_hooks = []
  sim.action_filter = None
  sim.pushes.append(push)
  det = None
  if trigger == "estimator" or iv.kind == "walk":
    det = Detector(sim, threshold, seed)
    sim.substep_hooks.append(det)
  mon = Trial(sim, t_onset, dist, SPEED, yaw)
  st = {"active": False, "t_trig": None, "t_end": None, "t_rel": None}
  mask = np.ones(sim.walker.nj, bool) if iv.joints == "all" else np.zeros(sim.walker.nj, bool)
  if iv.joints == "legs_waist":
    mask[LEGS_WAIST] = True

  def factor(t):
    if iv.s is None:
      return 1.0
    if st["active"]:
      return iv.s
    if st["t_rel"] is not None and t < st["t_rel"] + RAMP:
      return iv.s + (1 - iv.s) * (t - st["t_rel"]) / RAMP
    return 1.0

  def stiff_hook(s):
    f = factor(s.t)
    if f >= 1.0 or s._q_applied is None:
      return
    q = s.d.qpos[s.io.qadr]
    tgt = np.where(mask, q + f * (s._q_applied - q), s._q_applied)
    s.d.ctrl[s.io.act] = tgt

  if iv.s is not None:
    sim.pre_substep_hooks.append(stiff_hook)
  t_push_end = push.t0 + push.duration
  total = int(round((s0.BRANCH_LEAD + HORIZON) / sim.ctrl_dt))
  for _ in range(total):
    t = sim.t
    if iv.kind != "walk":
      if not st["active"] and st["t_rel"] is None:
        go = (t >= t_onset) if trigger == "oracle" else (det.fired_at is not None)
        if go:
          st["active"], st["t_trig"] = True, t
          st["t_end"] = t_push_end + iv.hold if trigger == "oracle" else det.last_fire + iv.hold
          if iv.v_slow is not None:
            sim.command((iv.v_slow, 0.0, 0.0))
      if st["active"]:
        if trigger == "estimator":
          st["t_end"] = max(st["t_end"], det.last_fire + iv.hold)
        if iv.max_window is not None and st["t_end"] > st["t_trig"] + iv.max_window:
          st["t_end"] = st["t_trig"] + iv.max_window
          st["capped"] = True
        if t >= st["t_end"]:
          st["active"], st["t_rel"] = False, t
          if iv.v_slow is not None:
            sim.command((SPEED, 0.0, 0.0))
    stop = mon.tick(sim.step())
    if on_tick is not None:
      on_tick(sim, st)
    if stop:
      break
  res = mon.result()
  tr = np.array(mon.track) if mon.track else np.zeros((1, 2))
  x0 = tr[0, 1]
  progress = float(tr[-1, 1] - x0)
  last = tr[tr[:, 0] >= tr[-1, 0] - 1.0]
  final_speed = float((last[-1, 1] - last[0, 1]) / max(last[-1, 0] - last[0, 0], 1e-6)) if len(last) > 1 else 0.0
  win_end = (st["t_rel"] - t_onset) if st["t_rel"] is not None else (np.nan if iv.kind == "walk" else HORIZON)
  t_resume = np.nan
  if not res["fell"]:
    start = 0.0 if iv.kind == "walk" else (win_end if np.isfinite(win_end) else HORIZON)
    for k in range(len(tr)):
      if tr[k, 0] < start + 1.0:
        continue
      j = np.searchsorted(tr[:, 0], tr[k, 0] - 1.0)
      if (tr[k, 1] - tr[j, 1]) >= 0.3:
        t_resume = float(tr[k, 0])
        break
  completed = len(tr) > 0 and tr[-1, 0] >= HORIZON - 2 * sim.ctrl_dt
  resumed = bool(completed and final_speed >= MIN_FINAL_SPEED)
  harm = bool(res["person_N"] > s0.HARM_N)
  res.update(
    intervention=iv.key, kind=iv.kind, trigger=trigger, threshold=threshold if trigger == "estimator" else None,
    t_trigger=(st["t_trig"] - t_onset) if st["t_trig"] is not None else np.nan,
    window_end=win_end, progress_m=progress, final_speed=final_speed, t_resume=t_resume, resumed=resumed,
    t_harm=mon.t_harm, harm=harm,
    late_harm=bool(harm and np.isfinite(win_end) and mon.t_harm > win_end),
    late_contact=bool(np.isfinite(res["t_contact"]) and np.isfinite(win_end) and res["t_contact"] > win_end),
    passed=bool((not harm) and (not res["fell"]) and (not res["damage"]) and resumed),
    capped=bool(st.get("capped", False)),
    det_fired=None if det is None else (np.nan if det.fired_at is None else det.fired_at - t_onset),
    det_max_before=None if det is None else det.max_F_before)
  sim.pre_substep_hooks = []
  sim.substep_hooks = []
  return res


def branch_state(sim: G1Sim, t_onset: float, dist: s0.Disturbance):
  """Walk the route to BRANCH_LEAD s before onset; return (snapshot, push, heading)."""
  sim.reset()
  sim.pre_substep_hooks = []
  sim.substep_hooks = []
  sim.action_filter = None
  sim.command((SPEED, 0.0, 0.0))
  for _ in range(int(round((t_onset - s0.BRANCH_LEAD) / sim.ctrl_dt))):
    sim.step()
  snap = sim.snapshot()
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
  tb = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
  return snap, dist.make(t_onset, yaw, tuple(sim.m.body_ipos[tb])), yaw


def false_alarms(walker, seconds: float = 20.0, onsets=(0.0,), thresholds=(35, 45, 55, 70, 90),
                 seed: int = 0) -> list[dict]:
  """Undisturbed walking on an empty floor: |F| trace of the observer -> firing episodes per threshold."""
  out = []
  for k, t0 in enumerate(onsets):
    sim = G1Sim(walker, scene_edit=s0.scene_edit(s0.Layout("empty"), np.zeros(2), 0.0))
    sim.command((SPEED, 0.0, 0.0))
    det = Detector(sim, 1e9, seed + k)
    sim.substep_hooks.append(det)
    trace = []
    for _ in range(int(round((seconds + t0) / sim.ctrl_dt))):
      sim.step()
      if sim.t > 1.0 + t0:                      # skip the start-up transient
        trace.append(float(np.linalg.norm(det.F)))
    trace = np.array(trace)
    row = {"run": k, "seconds": len(trace) * sim.ctrl_dt, "fell": bool(sim.fallen()), "max_F": float(trace.max())}
    for th in thresholds:
      above = trace >= th
      row[f"episodes_{th}"] = int(np.sum(above[1:] & ~above[:-1]) + above[0])
    out.append(row)
  return out
