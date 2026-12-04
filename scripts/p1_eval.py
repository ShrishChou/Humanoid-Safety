"""Phase 1 evaluation: can proprioception tell what external force acts on a walking G1, how fast, and
what kind it is?  Compares the deterministic momentum observers (several noise / gain / model-mismatch
settings), the observer + Kalman smoother, and the learned estimators, on the same held-out episodes.

    python scripts/p1_eval.py --data <dir>/heldout --learned results/5_safe_control_system/phase1_force_estimation/learned_proprio results/5_safe_control_system/phase1_force_estimation/learned_hybrid \
        --out results/5_safe_control_system/phase1_force_estimation
"""

from __future__ import annotations

import argparse
import ast
import json
from pathlib import Path

import numpy as np

from hsafe.observer import KalmanForce

TYPES = ("none", "impulse", "sustained", "hand_load", "contact", "slip")
CAND_TO_GROUP = {0: 0, 1: 1, 2: 2, 3: 3, 4: 2, 5: 3}       # pelvis, chest, l hand, r hand, l elbow, r elbow
FA_TARGET = 0.1                                             # false alarms per minute (1 per 10 min)
DT = 0.01


def load(d: Path):
  zs = [np.load(p, allow_pickle=False) for p in sorted(d.glob("*.npz"))]
  eps = []
  for z in zs:
    lens = z["lens"]
    starts = np.r_[0, np.cumsum(lens)[:-1]]
    obs_names = list(z["observers"])
    for k, (s, n) in enumerate(zip(starts, lens)):
      sl = slice(s, s + n)
      eps.append({"F": z["F"][sl], "Fobs": z["Fobs"][sl], "Cobs": z["Cobs"][sl], "type": z["type"][sl],
                  "t": z["t"][sl], "fall_t": float(z["fall_t"][k]), "meta": ast.literal_eval(str(z["meta"][k])),
                  "obs_names": obs_names})
  return eps


def episode_event(ep) -> tuple[int, float, float] | None:
  """(type, onset, end) of the episode's disturbance, from labels."""
  typ = ep["meta"]["type"]
  if typ == 0:
    return None
  act = np.nonzero(ep["type"] == typ)[0]
  if not len(act):
    return None
  return typ, float(ep["t"][act[0]]), float(ep["t"][act[-1]])


def scores(eps, name: str, preds=None, offsets=None):
  """Per-episode detection score s(t), total force estimate (3) and group estimate (5x3)."""
  out = []
  for i, ep in enumerate(eps):
    n = len(ep["t"])
    if name.startswith("obs:"):
      oi = ep["obs_names"].index(name[4:])
      F = ep["Fobs"][:, oi].astype(float)
      G = np.zeros((n, 5, 3))
      c = ep["Cobs"][:, oi]
      for k in range(n):
        if c[k] >= 0:
          G[k, CAND_TO_GROUP[int(c[k])]] = F[k]
      s = np.linalg.norm(F, axis=1)
    elif name.startswith("kf:"):
      oi = ep["obs_names"].index(name[3:])
      kf = KalmanForce(dt=DT)
      F = np.array([kf.update(f) for f in ep["Fobs"][:, oi].astype(float)])
      G = np.zeros((n, 5, 3))
      c = ep["Cobs"][:, oi]
      for k in range(n):
        if c[k] >= 0:
          G[k, CAND_TO_GROUP[int(c[k])]] = F[k]
      s = np.linalg.norm(F, axis=1)
    else:
      p = preds
      sl = slice(offsets[i], offsets[i] + n)
      G = np.nan_to_num(p["F"][sl])
      F = G.sum(1)
      if name.endswith("#force"):
        s = np.linalg.norm(F, axis=1)
      else:
        pd = 1.0 - np.nan_to_num(p["type"][sl][:, 0], nan=1.0)       # P(disturbance); no prediction yet -> 0
        s = np.minimum.reduce([pd, np.r_[0, pd[:-1]], np.r_[0, 0, pd[:-2]]])   # 3 consecutive samples
    out.append({"s": s, "F": F, "G": G})
  return out


def detection(eps, sc, thr):
  lat, fa_events, quiet_t = {}, 0, 0.0
  for ep, so in zip(eps, sc):
    s, t = so["s"], ep["t"]
    ev = episode_event(ep)
    on = s >= thr
    rising = np.nonzero(on & ~np.r_[False, on[:-1]])[0]
    if ev is None:
      quiet = np.ones(len(t), bool)
    else:
      typ, t_on, t_end = ev
      quiet = (t < t_on - 0.05) | (t > t_end + 1.5)
      if not np.isnan(ep["fall_t"]):
        quiet &= t < ep["fall_t"] - 1.0
      hit = np.nonzero(on & (t >= t_on) & (t <= t_on + 1.0))[0]
      lat.setdefault(typ, []).append(float(t[hit[0]] - t_on) if len(hit) else np.nan)
    if not np.isnan(ep["fall_t"]):
      quiet &= t < ep["fall_t"] - 1.0
    quiet_t += quiet.sum() * DT
    fa_events += int(np.isin(rising, np.nonzero(quiet)[0]).sum())
  return lat, fa_events / max(quiet_t / 60.0, 1e-9)


def pick_threshold(eps, sc, grid):
  """Lowest threshold whose false-alarm rate on quiet periods is <= FA_TARGET."""
  for thr in grid:
    _, fa = detection(eps, sc, thr)
    if fa <= FA_TARGET:
      return thr, fa
  return grid[-1], detection(eps, sc, grid[-1])[1]


def force_metrics(eps, sc):
  err, mag_t, mag_e, grp_ok, grp_n, by_type = [], [], [], 0, 0, {}
  for ep, so in zip(eps, sc):
    Ft = ep["F"].sum(1)
    act = np.linalg.norm(Ft, axis=1) > 5
    if not act.any():
      continue
    e = so["F"][act] - Ft[act]
    err.append(e)
    mag_t.append(np.linalg.norm(Ft[act], axis=1))
    mag_e.append(np.linalg.norm(so["F"][act], axis=1))
    gt = np.argmax(np.linalg.norm(ep["F"][act], axis=2), 1)
    ge = np.argmax(np.linalg.norm(so["G"][act], axis=2), 1)
    grp_ok += int((gt == ge).sum())
    grp_n += int(act.sum())
    typ = ep["meta"]["type"]
    by_type.setdefault(TYPES[typ], []).append(np.linalg.norm(e, axis=1))
  e = np.concatenate(err)
  mt, me = np.concatenate(mag_t), np.concatenate(mag_e)
  r2 = 1 - ((me - mt) ** 2).sum() / ((mt - mt.mean()) ** 2).sum()
  return {"rmse_N": float(np.sqrt((e ** 2).sum(1).mean())), "mag_R2": float(r2),
          "group_acc": grp_ok / max(grp_n, 1),
          "rmse_by_type": {k: float(np.sqrt((np.concatenate(v) ** 2).mean())) for k, v in by_type.items()}}


def impulse_size(eps, sc):
  """Median relative error of the estimated impulse (N s) for impulse events."""
  err = []
  for ep, so in zip(eps, sc):
    if ep["meta"]["type"] != 1:
      continue
    ev = episode_event(ep)
    if ev is None:
      continue
    _, t_on, _ = ev
    t = ep["t"]
    w = (t >= t_on - 0.02) & (t <= t_on + ep["meta"]["dur"] + 0.15)
    base = (t >= t_on - 0.3) & (t < t_on - 0.05)
    f = np.linalg.norm(so["F"], axis=1)
    b = np.median(f[base]) if base.any() else 0.0
    J_hat = np.clip(f[w] - b, 0, None).sum() * DT
    err.append(abs(J_hat - ep["meta"]["impulse"]) / ep["meta"]["impulse"])
  return {"median_rel_err": float(np.median(err)) if err else None, "n": len(err)}


def classify_learned(eps, preds, offsets, delays=(0.05, 0.1, 0.15, 0.3)):
  res = {d: {} for d in delays}
  for i, ep in enumerate(eps):
    ev = episode_event(ep)
    if ev is None:
      continue
    typ, t_on, _ = ev
    k0 = int(np.searchsorted(ep["t"], t_on))
    for dl in delays:
      k = int(np.searchsorted(ep["t"], t_on + dl))
      if k >= len(ep["t"]):
        continue
      P = preds["type"][offsets[i] + k0:offsets[i] + k + 1]
      if np.isnan(P).any() or not len(P):
        continue
      acc = P[:, 1:].sum(0)                    # belief accumulated since onset, over disturbance types
      res[dl].setdefault(TYPES[typ], []).append(int(np.argmax(acc)) + 1 == typ)
  return {f"{int(d * 1000)}ms": {k: float(np.mean(v)) for k, v in r.items()} for d, r in res.items()}


def classify_rule(eps, sc, thr, delays=(0.05, 0.1, 0.15, 0.3)):
  """Deterministic rule on the observer: impulse if the force has already decayed below thr/2,
  hand_load if isolated at a hand, sustained if still above thr after 0.25 s, else undecided."""
  res = {d: {} for d in delays}
  for ep, so in zip(eps, sc):
    ev = episode_event(ep)
    if ev is None:
      continue
    typ, t_on, _ = ev
    for dl in delays:
      k = int(np.searchsorted(ep["t"], t_on + dl))
      if k >= len(ep["t"]):
        continue
      w = slice(int(np.searchsorted(ep["t"], t_on)), k + 1)
      s = so["s"][w]
      if not (s >= thr).any():
        guess = 0
      else:
        first = np.argmax(s >= thr)
        hand = np.argmax(np.linalg.norm(so["G"][k], axis=1)) in (2, 3) and s[-1] >= thr
        if hand:
          guess = 3
        elif s[-1] < thr / 2:
          guess = 1
        elif (len(s) - first) * DT >= 0.25:
          guess = 2
        else:
          guess = -1
      res[dl].setdefault(TYPES[typ], []).append(guess == typ)
  return {f"{int(d * 1000)}ms": {k: float(np.mean(v)) for k, v in r.items()} for d, r in res.items()}


def fall_metrics(eps, preds, offsets):
  y, p, lead = [], [], []
  for i, ep in enumerate(eps):
    n = len(ep["t"])
    pf = preds["fall"][offsets[i]:offsets[i] + n, 0]
    ttf = ep["fall_t"] - ep["t"]
    ok = ~np.isnan(pf)
    y.append(((ttf > 0) & (ttf < 0.5))[ok])
    p.append(pf[ok])
  y, p = np.concatenate(y), np.concatenate(p)
  order = np.argsort(-p)
  tp = np.cumsum(y[order]) / max(y.sum(), 1)
  fp = np.cumsum(~y[order]) / max((~y).sum(), 1)
  auc = float(np.trapezoid(tp, fp))
  thr = np.quantile(p[~y], 0.999)              # 0.1 % of non-fall rows above threshold
  for i, ep in enumerate(eps):
    if np.isnan(ep["fall_t"]):
      continue
    n = len(ep["t"])
    pf = preds["fall"][offsets[i]:offsets[i] + n, 0]
    hit = np.nonzero((pf >= thr) & (ep["t"] <= ep["fall_t"]))[0]
    lead.append(float(ep["fall_t"] - ep["t"][hit[0]]) if len(hit) else 0.0)
  return {"auc": auc, "median_lead_s": float(np.median(lead)) if lead else None, "falls": len(lead)}


def evaluate(data: Path, learned: list[Path]) -> dict:
  eps = load(data)
  offsets = np.r_[0, np.cumsum([len(e["t"]) for e in eps])[:-1]]
  names = [f"obs:{o}" for o in eps[0]["obs_names"]] + ["kf:nom_k60"]
  report = {"episodes": len(eps), "types": {t: sum(e["meta"]["type"] == i for e in eps) for i, t in enumerate(TYPES)},
            "falls": int(sum(not np.isnan(e["fall_t"]) for e in eps)), "estimators": {}}
  grid_obs = np.r_[np.arange(10, 400, 5.0), np.arange(400, 1500, 25.0)]
  grid_p = np.r_[np.linspace(0.05, 0.99, 60), 1 - np.logspace(-2.1, -6, 40)]
  for nm in names + [str(p) for p in learned] + [str(p) + "#force" for p in learned]:
    is_learned = not nm.startswith(("obs:", "kf:"))
    preds = None
    if is_learned:
      f = Path(nm.split("#")[0]) / f"pred_{data.name}.npz"
      if not f.exists():
        continue
      preds = np.load(f)
      if len(preds["F"]) != int(offsets[-1] + len(eps[-1]["t"])):
        print(f"skip {nm}: predictions cover {len(preds['F'])} rows, data has a different count", flush=True)
        continue
    sc = scores(eps, nm, preds, offsets)
    thr, fa = pick_threshold(eps, sc, grid_p if (is_learned and not nm.endswith("#force")) else grid_obs)
    lat, _ = detection(eps, sc, thr)
    imp_bins = {}
    for ep, so in zip(eps, sc):
      if ep["meta"]["type"] == 1:
        J = ep["meta"]["impulse"]
        b = "5-10" if J < 10 else "10-20" if J < 20 else "20-30" if J < 30 else "30-40"
        l_, _ = detection([ep], [so], thr)
        imp_bins.setdefault(b, []).extend(l_.get(1, []))
    rep = {"threshold": float(thr), "false_alarms_per_min": float(fa),
           "latency_ms_median": {TYPES[k]: float(np.nanmedian(v) * 1000) if np.isfinite(v).any() else None
                                 for k, v in lat.items()},
           "detected_frac": {TYPES[k]: float(np.mean(np.isfinite(v))) for k, v in lat.items()},
           "impulse_latency_ms_by_Ns": {k: (float(np.nanmedian(v) * 1000) if np.isfinite(v).any() else None,
                                            float(np.mean(np.isfinite(v)))) for k, v in sorted(imp_bins.items())},
           "force": force_metrics(eps, sc), "impulse_size": impulse_size(eps, sc)}
    if is_learned and not nm.endswith("#force"):
      rep["classification"] = classify_learned(eps, preds, offsets)
      rep["fall"] = fall_metrics(eps, preds, offsets)
    elif not is_learned:
      rep["classification"] = classify_rule(eps, sc, thr)
    report["estimators"][nm.split("/")[-1]] = rep
    print(nm, json.dumps({k: rep[k] for k in ("threshold", "false_alarms_per_min", "latency_ms_median")}), flush=True)
  return report


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--data", nargs="+", required=True)
  ap.add_argument("--learned", nargs="*", default=[])
  ap.add_argument("--out", default="results/5_safe_control_system/phase1_force_estimation")
  a = ap.parse_args()
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  for d in a.data:
    rep = evaluate(Path(d), [Path(p) for p in a.learned])
    (out / f"eval_{Path(d).name}.json").write_text(json.dumps(rep, indent=1, default=float))


if __name__ == "__main__":
  main()
