"""Offline shadow-mode detection on recorded streams (scripts/shadow_streams.py).

  --stage score      per episode: detector score traces from the *measured* stream (Phase 1 G1 noise
                     model; optional injected sensor fault), saved next to the stream (scores_*.npz)
  --stage summarize  false alerts per hour (with exposure and exact Poisson 95% CI) and detection
                     within 100 / 200 / 500 ms, per controller and threshold; alert budget fitted on
                     the Dex3 clean calibration split (episodes with i % 4 == 0) and frozen (zero-shot);
                     fault confusion table

Detectors (no true push, perfect contact state, future command or controller id used):
  observer   momentum observer v2 on the robot-only model, |F| (N)
  cv         constant-velocity prediction of the next base angular velocity and joint velocities;
             score = RMS over channels of (change / sigma), sigma from the Dex3 calibration split

Faults (measured channels only; the simulator state used for scoring is untouched), 2 s from 1 s
after the start of clean episodes or 0.3 s before onset in disturbed ones:
  dropout    joint torques of the left leg read 0
  freeze     all joint velocities hold their last value
  bias       base angular velocity +0.3 rad/s (roll axis)
  lag        every channel delayed by 40 ms
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np  # noqa: E402

ROOT = Path.home() / "orcd/scratch/hsafe_streams"
CONTROLLERS = ("dex3", "sumo", "apex", "supermimic")
FAULTS = ("none", "dropout", "freeze", "bias", "lag")
THRESH = {"observer": [20, 25, 30, 35, 45, 55, 70, 90, 120, 160], "cv": [2, 3, 4, 5, 6, 8, 10, 14, 20, 30]}


def fault_window(meta, t):
  t0 = (meta["push_t0"] - 0.3) if meta.get("push_t0") is not None else 1.0
  return (t >= t0) & (t < t0 + 2.0), t0


def apply_fault(kind, t, qpos, qvel, tau, meta):
  if kind == "none":
    return qpos, qvel, tau
  qpos, qvel, tau = qpos.copy(), qvel.copy(), tau.copy()
  w, t0 = fault_window(meta, t)
  idx = np.where(w)[0]
  if len(idx) == 0:
    return qpos, qvel, tau
  if kind == "dropout":
    tau[idx, 6:12] = 0.0
  elif kind == "freeze":
    qvel[idx, 6:] = qvel[idx[0] - 1, 6:]
  elif kind == "bias":
    qvel[idx, 3] += 0.3
  elif kind == "lag":
    lag = 8                                          # 40 ms at 200 Hz
    for arr in (qpos, qvel, tau):
      src = np.clip(idx - lag, 0, None)
      arr[idx] = arr[src]
  return qpos, qvel, tau


def score_episode(path: Path, fault: str, seed: int):
  from hsafe.observer import ObserverV2
  from hsafe.yield_resume import Noise, robot_model
  z = np.load(path)
  meta = json.loads(str(z["meta"]))
  t, qpos, qvel, tau = z["t"], z["qpos"].astype(np.float64), z["qvel"].astype(np.float64), z["tau"].astype(np.float64)
  qpos, qvel, tau = apply_fault(fault, t, qpos, qvel, tau, meta)
  m = robot_model()
  obs = ObserverV2(m)
  noise = Noise(np.random.default_rng(seed), m.nv)
  F = np.zeros(len(t))
  mv = np.zeros_like(qvel)
  f = np.zeros(3)
  for k in range(len(t)):
    meas = noise(qpos[k], qvel[k], tau[k])
    mv[k] = meas.qvel
    obs.update(meas)
    if k % 2 == 1:
      _, f, _ = obs.isolate(obs.r)
    F[k] = np.linalg.norm(f)
  # constant-velocity surprise at the control rate (every 4 physics steps): change of measured
  # base angular velocity (3) and joint velocities (29)
  ctrl = mv[3::4, 3:]
  d = np.vstack([np.zeros((1, ctrl.shape[1])), np.diff(ctrl, axis=0)])
  return dict(t=t, F=F, t_ctrl=t[3::4], dv=d.astype(np.float32), meta=meta)


def events(t, s, thr, persist=2, merge=0.5):
  """Alert onsets: score >= thr for `persist` consecutive samples; onsets within `merge` s merged."""
  above = s >= thr
  run = np.convolve(above.astype(int), np.ones(persist, int), "full")[:len(above)] >= persist
  on = np.where(run & ~np.r_[False, run[:-1]])[0]
  out, last = [], -1e9
  for i in on:
    if t[i] - last > merge:
      out.append(t[i])
    last = t[i]
  return np.array(out)


def poisson_ci(k, T):
  """Exact (Garwood) 95% CI of a rate k / T."""
  from scipy.stats import chi2
  lo = 0.0 if k == 0 else chi2.ppf(0.025, 2 * k) / 2
  hi = chi2.ppf(0.975, 2 * k + 2) / 2
  return lo / T, hi / T


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--stage", required=True, choices=("score", "summarize"))
  ap.add_argument("--controller", default="dex3")
  ap.add_argument("--shard", type=int, default=0)
  ap.add_argument("--nshards", type=int, default=1)
  ap.add_argument("--faults", default="none")
  ap.add_argument("--out", default="results/7_supervisor/shadow")
  ap.add_argument("--root", default=str(ROOT))
  a = ap.parse_args()
  globals()["ROOT"] = Path(a.root)
  if a.stage == "score":
    files = sorted((ROOT / a.controller).glob(f"{a.controller}_*.npz"))[a.shard::a.nshards]
    for p in files:
      for fault in a.faults.split(","):
        if fault != "none" and "clean" in p.name and int(p.stem.split("_")[-1]) % 4 != 1:
          continue                                 # faults on the i % 4 == 1 clean subset (calibration i % 4 == 0 stays fault-free)
        o = p.with_name(f"scores_{fault}_" + p.name)
        if o.exists():
          continue
        r = score_episode(p, fault, seed=int(p.stem.split("_")[-1]) + 17)   # same noise draw for every fault variant
        np.savez_compressed(o, t=r["t"], F=r["F"].astype(np.float32), t_ctrl=r["t_ctrl"], dv=r["dv"], meta=json.dumps(r["meta"]))
    print("scored", len(files), "streams of", a.controller)
    return
  summarize(Path(a.out))


def load_scores(ctrl, fault="none"):
  out = []
  for p in sorted((ROOT / ctrl).glob(f"scores_{fault}_{ctrl}_*.npz")):
    z = np.load(p)
    out.append(dict(name=p.name, t=z["t"], F=z["F"], t_ctrl=z["t_ctrl"], dv=z["dv"], meta=json.loads(str(z["meta"]))))
  return out


def cv_score(ep, sigma):
  return np.sqrt(np.mean((ep["dv"] / sigma) ** 2, axis=1))


def fall_time(ctrl, meta):
  """First time the harness fall criterion holds (tilt > 70 deg, pelvis < 0.45 m, non-foot ground contact)."""
  z = np.load(ROOT / ctrl / f"{ctrl}_{meta['kind']}_{meta['i']:04d}.npz")
  t, q = z["t"], z["qpos"]
  tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 4] ** 2 + q[:, 5] ** 2), -1, 1)))
  bad = np.flatnonzero((tilt > 70) | (q[:, 2] < 0.45))
  ts = [t[bad[0]]] if len(bad) else []
  g = np.flatnonzero(z["ground_other"])
  if len(g):
    ts.append(t[min(4 * g[0] + 3, len(t) - 1)])
  return min(ts) if ts else math.inf


def nominal(c, e):
  """Clean episodes enter false-alarm exposure only if the controller did not fail: walkers did not fall;
  SuperMimic did not terminate (deliberate ground contact in a tracked clip is nominal and stays)."""
  m = e["meta"]
  if c == "supermimic":
    return not m.get("sm_terminated")
  return not m.get("fell")


def summarize(out: Path):
  out.mkdir(parents=True, exist_ok=True)
  data = {c: load_scores(c) for c in CONTROLLERS}
  calib = [e for e in data["dex3"] if e["meta"]["kind"] == "clean" and e["meta"]["i"] % 4 == 0]
  sigma = np.std(np.vstack([e["dv"][25:] for e in calib]), axis=0) + 1e-6       # skip the first 0.5 s
  res = {"sigma_source": f"dex3 clean calibration split ({len(calib)} episodes)", "controllers": {}}
  # pre-registered budget: 1 false alert per hour on the calibration split
  budget = 1.0

  def det_scores(e, det):
    return (e["t"], e["F"]) if det == "observer" else (e["t_ctrl"], cv_score(e, sigma))

  cal_T = sum(e["t"][-1] - e["t"][0] - 1.0 for e in calib) / 3600
  chosen = {}
  for det in ("observer", "cv"):
    rates = []
    for thr in THRESH[det]:
      n = sum(len([x for x in events(*det_scores(e, det), thr) if x > e["t"][0] + 1.0]) for e in calib)
      rates.append((thr, n / cal_T))
    ok = [thr for thr, r in rates if r <= budget]
    chosen[det] = min(ok) if ok else max(THRESH[det])
  res["budget_per_hour"] = budget
  res["thresholds_fitted_on_dex3_calibration"] = chosen
  res["calibration_hours"] = cal_T
  for c, eps in data.items():
    if not eps:
      continue
    clean_all = [e for e in eps if e["meta"]["kind"] == "clean" and not (c == "dex3" and e["meta"]["i"] % 4 == 0)]
    clean = [e for e in clean_all if nominal(c, e)]
    dist_all = [e for e in eps if e["meta"]["kind"] == "disturbed"]
    dist = [e for e in dist_all if not (e["meta"].get("fell") and fall_time(c, e["meta"]) < e["meta"]["push_t0"])]
    T = sum(e["t"][-1] - e["t"][0] - 1.0 for e in clean) / 3600
    rc = {"clean_hours": T, "n_clean": len(clean), "n_clean_excluded_failed": len(clean_all) - len(clean),
          "excluded": sorted(e["meta"].get("clip_name") or e["meta"]["i"] for e in clean_all if not nominal(c, e)),
          "n_disturbed": len(dist), "n_disturbed_excluded_fell_before_onset": len(dist_all) - len(dist), "curves": {}}
    for det in ("observer", "cv"):
      cur = []
      for thr in THRESH[det]:
        k = sum(len([x for x in events(*det_scores(e, det), thr) if x > e["t"][0] + 1.0]) for e in clean)
        lo, hi = poisson_ci(k, T) if T > 0 else (math.nan, math.nan)
        lat = []
        pre = 0
        for e in dist:
          ev = events(*det_scores(e, det), thr)
          t0 = e["meta"]["push_t0"]
          if np.any((ev > t0 - 2.0) & (ev < t0)):
            pre += 1
          post = ev[ev >= t0]
          lat.append(post[0] - t0 if len(post) else np.inf)
        lat = np.array(lat)
        fin = lat[np.isfinite(lat)]
        by = {}
        for dn in ("impulse20", "impulse35", "push60", "push120"):
          ll = np.array([l for l, e in zip(lat, dist) if e["meta"]["dist"] == dn])
          by[dn] = dict(within_200ms=float(np.mean(ll <= 0.2)) if len(ll) else math.nan,
                        median_ms=1000 * float(np.median(ll[np.isfinite(ll)])) if np.isfinite(ll).any() else math.nan)
        cur.append(dict(threshold=thr, false_alerts=k, per_hour=k / T if T else math.nan, ci95=[lo, hi],
                        detect_100ms=float(np.mean(lat <= 0.1)) if len(lat) else math.nan,
                        detect_200ms=float(np.mean(lat <= 0.2)) if len(lat) else math.nan,
                        detect_500ms=float(np.mean(lat <= 0.5)) if len(lat) else math.nan,
                        latency_median_ms=1000 * float(np.median(fin)) if len(fin) else math.nan,
                        latency_p90_ms=1000 * float(np.percentile(fin, 90)) if len(fin) else math.nan,
                        alert_in_2s_before_onset=pre / max(len(dist), 1), by_disturbance=by))
      rc["curves"][det] = cur
      rc[f"at_budget_{det}"] = next(x for x in cur if x["threshold"] == chosen[det])
    res["controllers"][c] = rc
  # fault confusion (observer and cv at the frozen thresholds)
  conf = {}
  for c in CONTROLLERS:
    for fault in FAULTS[1:]:
      eps = load_scores(c, fault)
      if not eps:
        continue
      for det in ("observer", "cv"):
        rows = []
        for e in eps:
          if e["meta"]["kind"] == "clean" and not nominal(c, e):
            continue
          tt, s = det_scores(e, det)
          ev = events(tt, s, chosen[det])
          w0 = (e["meta"]["push_t0"] - 0.3) if e["meta"].get("push_t0") is not None else 1.0
          in_fault = np.any((ev >= w0) & (ev < w0 + 2.0))
          if e["meta"]["kind"] == "clean":
            rows.append(("fault_only", bool(in_fault)))
          else:
            t0 = e["meta"]["push_t0"]
            post = ev[ev >= t0]
            rows.append(("fault_and_disturbance", bool(len(post) and post[0] - t0 <= 0.2)))
        fo = [x for k, x in rows if k == "fault_only"]
        fd = [x for k, x in rows if k == "fault_and_disturbance"]
        conf[f"{c}|{fault}|{det}"] = dict(fault_only_n=len(fo), fault_only_alert=float(np.mean(fo)) if fo else math.nan,
                                          fault_plus_disturbance_n=len(fd),
                                          fault_plus_disturbance_detect_200ms=float(np.mean(fd)) if fd else math.nan)
  res["fault_confusion"] = conf
  (out / "summary.json").write_text(json.dumps(res, indent=1, default=float))
  print(json.dumps({c: {d: {k: v for k, v in r[f"at_budget_{d}"].items() if k != "by_disturbance"} for d in ("observer", "cv")}
                    for c, r in res["controllers"].items()}, indent=1, default=float))
  print("thresholds", chosen, "calibration hours", round(cal_T, 2))


if __name__ == "__main__":
  main()
