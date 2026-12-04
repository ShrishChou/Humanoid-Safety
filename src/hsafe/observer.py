"""Proprioceptive external-force estimation for a floating-base humanoid (deterministic, model-based).

Momentum observer (De Luca / Haddadin; no joint accelerations needed). With generalized momentum
p = M(q) v and the identity  p_dot = tau + tau_ext - c(q, v) + M_dot v  (c = Coriolis + gravity,
MuJoCo's qfrc_bias), the residual

    r_k = K ( p_k - p_0 - sum_i (tau_i - c_i + M_dot_i v_i + r_{i-1}) h )

is a first-order low-pass (bandwidth K) of tau_ext: every external generalized force, i.e. the foot
contacts AND any push, object contact or hand load. It is itself the "filter": K trades latency
(1/K) against noise.

Isolation / identification. tau_ext = sum_feet J_f^T w_f + J_c^T F_c (+ noise). The six joint
torques of a stance leg determine that foot's 6D wrench, so foot forces are separable from an
external force elsewhere: what the base rows cannot explain with the feet is external. For each
candidate contact point c (pelvis, chest, left/right hand, left/right elbow) a weighted least-squares
fit [feet, c] is compared with feet-only; the candidate with the largest residual reduction is
selected if the reduction is significant, and its force is the estimate (isolation + identification).

Inputs are what a G1 provides: joint positions/velocities, joint torques (motor-current estimates;
callers add noise and gain error), base orientation (IMU) and a base-velocity estimate (state
estimator). The model is the robot's MuJoCo model (nominal masses).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

CANDIDATES = {                       # name -> (body, point offset in body frame)
  "pelvis": ("robot/pelvis", (0.0, 0.0, 0.0)),
  "chest": ("robot/torso_link", (0.0, 0.0, 0.25)),
  "left_hand": ("robot/left_wrist_yaw_link", (0.10, 0.0, 0.0)),
  "right_hand": ("robot/right_wrist_yaw_link", (0.10, 0.0, 0.0)),
  "left_elbow": ("robot/left_elbow_link", (0.0, 0.0, 0.0)),
  "right_elbow": ("robot/right_elbow_link", (0.0, 0.0, 0.0)),
}
FEET = ("robot/left_ankle_roll_link", "robot/right_ankle_roll_link")


@dataclass
class Measurement:
  """One physics-rate sample of what the robot measures (generalized coordinates, MuJoCo layout)."""
  qpos: np.ndarray            # base pose from the state estimator + joint encoders
  qvel: np.ndarray            # base velocity estimate + joint velocities
  tau: np.ndarray             # generalized actuator force (zeros on base dofs), measured


class MomentumObserver:
  def __init__(self, m: mujoco.MjModel, gain: float = 60.0, row_weights: np.ndarray | None = None):
    self.m = m
    self.d = mujoco.MjData(m)               # private data: the observer's own model evaluations
    self.K = gain
    self.nv = m.nv
    self.M = np.zeros((m.nv, m.nv))
    self.M_prev = None
    self.r = np.zeros(m.nv)
    self.integral = np.zeros(m.nv)
    self.p0 = None
    self.h = m.opt.timestep
    self.w = np.ones(m.nv) if row_weights is None else row_weights
    self.bodies = {k: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) for k, (b, _) in CANDIDATES.items()}
    self.offsets = {k: np.asarray(o, float) for k, (_, o) in CANDIDATES.items()}
    self.feet = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) for b in FEET]

  def reset(self) -> None:
    self.M_prev, self.p0 = None, None
    self.r[:] = 0
    self.integral[:] = 0

  def update(self, meas: Measurement) -> np.ndarray:
    """Advance one physics step; returns the generalized residual r (estimate of tau_ext)."""
    d, m = self.d, self.m
    d.qpos[:] = meas.qpos
    d.qvel[:] = meas.qvel
    mujoco.mj_forward(m, d)
    mujoco.mj_fullM(m, d, self.M)
    v = meas.qvel
    p = self.M @ v
    if self.p0 is None:
      self.p0 = p.copy()
      self.M_prev = self.M.copy()
      return self.r
    Mdot_v = (self.M - self.M_prev) / self.h @ v
    self.M_prev = self.M.copy()
    beta = meas.tau + d.qfrc_passive - d.qfrc_bias + Mdot_v
    self.integral += (beta + self.r) * self.h
    self.r = self.K * (p - self.p0 - self.integral)
    return self.r

  # -- isolation / identification -------------------------------------------------------------------
  def jacobians(self) -> tuple[np.ndarray, dict]:
    """Feet: 6D wrench columns at the ankle-roll origin; candidates: 3D point-force columns."""
    m, d = self.m, self.d
    jp, jr = np.zeros((3, self.nv)), np.zeros((3, self.nv))
    cols = []
    for b in self.feet:
      mujoco.mj_jacBody(m, d, jp, jr, b)
      cols.append(np.vstack([jp, jr]).T.copy())         # nv x 6
    A_feet = np.hstack(cols)
    A_c = {}
    for k, b in self.bodies.items():
      pt = d.xpos[b] + d.xmat[b].reshape(3, 3) @ self.offsets[k]
      mujoco.mj_jac(m, d, jp, jr, pt, b)
      A_c[k] = jp.T.copy()                               # nv x 3
    return A_feet, A_c

  def isolate(self, r: np.ndarray, min_gain: float = 0.0) -> tuple[str | None, np.ndarray, dict]:
    """Best single external contact explaining r beyond the feet. Returns (candidate or None,
    world force estimate (3), diagnostics)."""
    A_feet, A_c = self.jacobians()
    W = self.w
    def fit(A):
      x, *_ = np.linalg.lstsq(A * W[:, None], r * W, rcond=None)
      res = (r - A @ x) * W
      return x, float(res @ res)
    _, ssr0 = fit(A_feet)
    best, best_ssr, best_x = None, ssr0, None
    ssr = {}
    for k, A in A_c.items():
      x, s = fit(np.hstack([A_feet, A]))
      ssr[k] = s
      if s < best_ssr:
        best, best_ssr, best_x = k, s, x
    gain = (ssr0 - best_ssr) / max(ssr0, 1e-9)
    if best is None or gain < min_gain:
      return None, np.zeros(3), {"ssr0": ssr0, "gain": gain}
    return best, best_x[12:15], {"ssr0": ssr0, "gain": gain, "ssr": ssr}

  def all_forces(self, r: np.ndarray) -> np.ndarray:
    """Joint fit of feet + every candidate (ridge-regularized); returns candidate forces (n_c x 3)."""
    A_feet, A_c = self.jacobians()
    A = np.hstack([A_feet] + list(A_c.values()))
    W = self.w
    lam = 1e-3
    Aw = A * W[:, None]
    x = np.linalg.solve(Aw.T @ Aw + lam * np.eye(A.shape[1]), Aw.T @ (r * W))
    return x[12:].reshape(-1, 3)


@dataclass
class KalmanForce:
  """Constant-velocity Kalman smoother on a 3D force estimate (per axis): state [F, F_dot]."""
  q: float = 2e4           # process noise on F_ddot (N^2/s^3)
  r_meas: float = 25.0     # measurement noise variance (N^2)
  dt: float = 0.005
  x: np.ndarray = field(default_factory=lambda: np.zeros((3, 2)))
  P: np.ndarray = field(default_factory=lambda: np.tile(np.eye(2) * 100.0, (3, 1, 1)))

  def update(self, z: np.ndarray) -> np.ndarray:
    dt = self.dt
    F = np.array([[1, dt], [0, 1]])
    Q = self.q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
    H = np.array([[1.0, 0.0]])
    for a in range(3):
      x = F @ self.x[a]
      P = F @ self.P[a] @ F.T + Q
      S = H @ P @ H.T + self.r_meas
      Kg = P @ H.T / S
      x = x + (Kg * (z[a] - H @ x)).ravel()
      P = (np.eye(2) - Kg @ H) @ P
      self.x[a], self.P[a] = x, P
    return self.x[:, 0].copy()


class AccelInverseDynamics:
  """Deterministic alternative to the momentum observer: tau_ext = M v_dot + c - tau, with the base
  linear acceleration measured by the IMU accelerometer (no velocity differentiation), base angular
  and joint accelerations from first-order low-passed derivatives of gyro / joint velocities.

  `cutoff_hz` is the low-pass on the derivative signals and on the output (the filter: latency vs
  noise). Accelerometer: MuJoCo `accelerometer` convention (proper acceleration a - g, in the sensor
  site frame).
  """

  def __init__(self, m: mujoco.MjModel, imu_site: str = "robot/imu_in_pelvis", cutoff_hz: float = 20.0,
               row_weights: np.ndarray | None = None):
    self.obs = MomentumObserver(m, row_weights=row_weights)   # reuse model data, Jacobians, isolation
    self.m, self.d = m, self.obs.d
    self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, imu_site)
    self.h = m.opt.timestep
    self.alpha = 1 - np.exp(-2 * np.pi * cutoff_hz * self.h)
    self.v_prev = None
    self.vdot = np.zeros(m.nv)
    self.r = np.zeros(m.nv)
    self.M = np.zeros((m.nv, m.nv))

  def reset(self) -> None:
    self.v_prev = None
    self.vdot[:] = 0
    self.r[:] = 0

  def update(self, meas: Measurement, acc_site: np.ndarray) -> np.ndarray:
    m, d = self.m, self.d
    d.qpos[:] = meas.qpos
    d.qvel[:] = meas.qvel
    mujoco.mj_forward(m, d)
    mujoco.mj_fullM(m, d, self.M)
    v = meas.qvel
    if self.v_prev is None:
      self.v_prev = v.copy()
      return self.r
    raw = (v - self.v_prev) / self.h
    self.v_prev = v.copy()
    # base linear acceleration (world, pelvis origin) from the accelerometer
    R_s = d.site_xmat[self.site].reshape(3, 3)
    w_body = v[3:6]
    pelvis = m.site_bodyid[self.site]
    R_b = d.xmat[pelvis].reshape(3, 3)
    r_off = d.site_xpos[self.site] - d.xpos[pelvis]
    w = R_b @ w_body
    alpha_w = R_b @ self.vdot[3:6]
    a_site = R_s @ acc_site + m.opt.gravity
    a_origin = a_site - np.cross(alpha_w, r_off) - np.cross(w, np.cross(w, r_off))
    raw[0:3] = a_origin
    self.vdot = self.vdot + self.alpha * (raw - self.vdot)
    tau_ext = self.M @ self.vdot + d.qfrc_bias - d.qfrc_passive - meas.tau
    self.r = self.r + self.alpha * (tau_ext - self.r)
    return self.r

  def isolate(self, r: np.ndarray, min_gain: float = 0.0):
    return self.obs.isolate(r, min_gain)


class ObserverV2:
  """Momentum observer with the three fixes for walking:
  1. noise-whitened isolation: least-squares rows weighted by 1/sigma, sigma calibrated per row on a
     standing robot with the G1 noise model (observer_row_noise.npy); base-force rows are ~50x
     noisier than joint-torque rows (velocity-estimate noise), so they must not dominate the fit;
  2. footstep gating: while a foot is landing or lifting (sole below 6 cm and |vertical speed|
     above 0.15 m/s) the estimate is held, because impact transients are not external forces;
  3. contact-point persistence: a newly isolated point is accepted only if it wins 2 of the last 3
     samples; then a constant-velocity Kalman smoother on the force.
  """

  def __init__(self, m: mujoco.MjModel, gain: float = 60.0, gate: bool = True, kalman: bool = True):
    from pathlib import Path
    sd = np.load(Path(__file__).with_name("observer_row_noise.npy"))
    self.obs = MomentumObserver(m, gain, row_weights=1.0 / np.maximum(sd, 1e-3))
    self.gate, self.kalman = gate, kalman
    self.kf = KalmanForce(dt=m.opt.timestep)
    self.hist: list = []
    self.cand, self.F = None, np.zeros(3)
    self.r = self.obs.r
    self.feet = self.obs.feet

  def update(self, meas: Measurement) -> np.ndarray:
    self.r = self.obs.update(meas)
    return self.r

  def _transition(self) -> bool:
    d = self.obs.d
    v = np.zeros(6)
    for b in self.feet:
      mujoco.mj_objectVelocity(self.obs.m, d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0)
      if d.xpos[b][2] < 0.06 and abs(v[5]) > 0.15:
        return True
    return False

  def isolate(self, r: np.ndarray, min_gain: float = 0.0):
    if self.gate and self._transition():
      return self.cand, self.F.copy(), {"gated": True}
    c, f, diag = self.obs.isolate(r, min_gain)
    self.hist = (self.hist + [c])[-3:]
    if c != self.cand and self.hist.count(c) < 2:
      c = self.cand                                      # not yet persistent: keep the previous point
      if c is not None:
        x, *_ = np.linalg.lstsq(*self._design(r, c), rcond=None)
        f = x[12:15]
      else:
        f = np.zeros(3)
    self.cand = c
    self.F = self.kf.update(f) if self.kalman else f
    return c, self.F.copy(), diag

  def _design(self, r, c):
    A_feet, A_c = self.obs.jacobians()
    A = np.hstack([A_feet, A_c[c]])
    W = self.obs.w
    return A * W[:, None], r * W
