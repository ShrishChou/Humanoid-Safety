"""Phase 1: learned disturbance estimator (temporal CNN over 0.2 s of proprioception).

Heads (separate trunks, see G1-Force-Movement RESULTS: shared trunks leaked between outputs):
  force   external force per body group (pelvis, torso, left arm, right arm, legs), N
  type    active disturbance type (none, impulse, sustained, hand_load, contact, slip)
  fall    fall within the next 0.5 s (logit); time-to-fall regression where a fall follows
Variants:  --inputs proprio   noisy G1 signals only
           --inputs hybrid    + momentum-observer residual (K=60, nominal noise) and its isolated force

    python scripts/p1_learn.py --data <dir>/train --val <dir>/heldout --inputs hybrid --out results/5_safe_control_system/phase1_force_estimation/learned_hybrid
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

H = 20                 # 0.2 s at 100 Hz
FALL_H = 0.5           # s


def load(d: Path, inputs: str):
  zs = [np.load(p, allow_pickle=False) for p in sorted(d.glob("*.npz"))]
  X, F, T, ep_id, t_rel, fall_t, obs_k = [], [], [], [], [], [], []
  eid = 0
  for z in zs:
    lens = z["lens"]
    starts = np.r_[0, np.cumsum(lens)[:-1]]
    x = z["X"]
    if inputs == "hybrid":
      oi = list(z["observers"]).index("nom_k60")
      cand = z["Cobs"][:, oi]
      onehot = np.zeros((len(cand), 7), np.float32)
      onehot[np.arange(len(cand)), cand + 1] = 1
      x = np.concatenate([x, z["R"], z["Fobs"][:, oi], onehot], 1)
    for k, (s, n) in enumerate(zip(starts, lens)):
      X.append(x[s:s + n]); F.append(z["F"][s:s + n]); T.append(z["type"][s:s + n])
      t_rel.append(z["t"][s:s + n]); ep_id.append(np.full(n, eid)); fall_t.append(np.full(n, z["fall_t"][k]))
      eid += 1
  X, F, T = np.concatenate(X), np.concatenate(F), np.concatenate(T)
  ep_id, t_rel, fall_t = np.concatenate(ep_id), np.concatenate(t_rel), np.concatenate(fall_t)
  ttf = fall_t - t_rel
  return X.astype(np.float32), F.astype(np.float32), T.astype(np.int64), ep_id, ttf.astype(np.float32)


def windows(ep_id: np.ndarray) -> np.ndarray:
  """Row indices that have H rows of history from the same episode."""
  ok = np.ones(len(ep_id), bool)
  ok[:H - 1] = False
  same = ep_id[H - 1:] == ep_id[:len(ep_id) - H + 1]
  ok[H - 1:] &= same
  return np.nonzero(ok)[0]


class Trunk(nn.Module):
  def __init__(self, n_in: int, width: int = 128):
    super().__init__()
    self.net = nn.Sequential(nn.Conv1d(n_in, width, 5, padding=2), nn.ELU(),
                             nn.Conv1d(width, width, 5, padding=2, dilation=1), nn.ELU(),
                             nn.Conv1d(width, width, 3, padding=2, dilation=2), nn.ELU())
    self.head = nn.Sequential(nn.Linear(width * 2, 256), nn.ELU())

  def forward(self, x):                      # x: B x H x n_in
    h = self.net(x.transpose(1, 2))
    return self.head(torch.cat([h[:, :, -1], h.mean(2)], 1))


class Estimator(nn.Module):
  def __init__(self, n_in: int, mu: np.ndarray, sd: np.ndarray):
    super().__init__()
    self.register_buffer("mu", torch.as_tensor(mu))
    self.register_buffer("sd", torch.as_tensor(sd))
    self.t_force, self.t_type, self.t_fall = Trunk(n_in), Trunk(n_in), Trunk(n_in)
    self.head_force = nn.Linear(256, 15)
    self.head_type = nn.Linear(256, 6)
    self.head_fall = nn.Linear(256, 2)

  def forward(self, x):
    x = (x - self.mu) / self.sd
    return (self.head_force(self.t_force(x)).view(-1, 5, 3) * 50.0, self.head_type(self.t_type(x)),
            self.head_fall(self.t_fall(x)))


def batch(X, idx, dev):
  off = np.arange(-H + 1, 1)
  return torch.as_tensor(X[idx[:, None] + off[None]], device=dev)


def predict(net, a, dev, out) -> None:
  """Predictions on each held-out set, saved for p1_eval.py."""
  net.eval()
  for vdir in a.val:
    Xv, _, _, Ev, _ = load(Path(vdir), a.inputs)
    idxv = windows(Ev)
    preds = {"F": np.full((len(Xv), 5, 3), np.nan, np.float32), "type": np.full((len(Xv), 6), np.nan, np.float32),
             "fall": np.full((len(Xv), 2), np.nan, np.float32)}
    with torch.no_grad():
      for b in range(0, len(idxv), 4096):
        j = idxv[b:b + 4096]
        pf, pt, pl = net(batch(Xv, j, dev))
        preds["F"][j] = pf.cpu().numpy()
        preds["type"][j] = torch.softmax(pt, 1).cpu().numpy()
        preds["fall"][j] = torch.cat([torch.sigmoid(pl[:, :1]), pl[:, 1:]], 1).cpu().numpy()
    np.savez_compressed(out / f"pred_{Path(vdir).name}.npz", **preds)


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--data", nargs="+", required=True, help="one or more training sets (e.g. several walkers)")
  ap.add_argument("--predict-only", action="store_true", help="load <out>/estimator.pt and only predict --val")
  ap.add_argument("--val", nargs="+", required=True, help="held-out sets to predict (first one is reported)")
  ap.add_argument("--inputs", choices=("proprio", "hybrid"), default="proprio")
  ap.add_argument("--out", required=True)
  ap.add_argument("--epochs", type=int, default=12)
  a = ap.parse_args()
  dev = "cuda" if torch.cuda.is_available() else "cpu"
  torch.manual_seed(0)
  out = Path(a.out)
  if a.predict_only:
    cfg = __import__("json").loads((out / "config.json").read_text())
    sd = torch.load(out / "estimator.pt", map_location=dev)
    net = Estimator(cfg["n_in"], sd["mu"].cpu().numpy(), sd["sd"].cpu().numpy()).to(dev)
    net.load_state_dict(sd)
    return predict(net, a, dev, out)
  parts = [load(Path(d), a.inputs) for d in a.data]
  X, F, T, TTF = (np.concatenate([p[i] for p in parts]) for i in (0, 1, 2, 4))
  E = np.concatenate([p[3] + 1_000_000 * k for k, p in enumerate(parts)])
  idx = windows(E)
  mu, sd = X.mean(0), X.std(0) + 1e-3
  net = Estimator(X.shape[1], mu, sd).to(dev)
  opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=1e-4)
  sched = torch.optim.lr_scheduler.OneCycleLR(opt, 1e-3, total_steps=a.epochs * (len(idx) // 1024 + 1))
  # class weights: disturbance rows are rare
  cw = torch.as_tensor(1.0 / np.maximum(np.bincount(T[idx], minlength=6), 1) ** 0.5, dtype=torch.float32,
                       device=dev)
  cw = cw / cw.mean()
  Ft, Tt = torch.as_tensor(F, device=dev), torch.as_tensor(T, device=dev)
  fall_soon = torch.as_tensor((TTF > 0) & (TTF < FALL_H), device=dev).float()
  ttf_t = torch.as_tensor(np.nan_to_num(TTF, nan=-1.0), device=dev)
  t0 = time.time()
  for ep in range(a.epochs):
    net.train()
    perm = np.random.permutation(idx)
    for b in range(0, len(perm), 1024):
      j = perm[b:b + 1024]
      xb = batch(X, j, dev)
      jt = torch.as_tensor(j, device=dev)
      pf, pt, pl = net(xb)
      lf = nn.functional.huber_loss(pf, Ft[jt], delta=20.0)
      lt = nn.functional.cross_entropy(pt, Tt[jt], weight=cw)
      ll = nn.functional.binary_cross_entropy_with_logits(pl[:, 0], fall_soon[jt])
      has = (ttf_t[jt] > 0) & (ttf_t[jt] < 2.0)
      lttf = nn.functional.l1_loss(pl[has, 1], ttf_t[jt][has]) if has.any() else torch.zeros((), device=dev)
      loss = lf / 20.0 + lt + ll + lttf
      opt.zero_grad()
      loss.backward()
      opt.step()
      sched.step()
    print(f"epoch {ep} loss {float(loss):.3f} ({time.time() - t0:.0f}s)", flush=True)
  out.mkdir(parents=True, exist_ok=True)
  torch.save(net.state_dict(), out / "estimator.pt")
  (out / "config.json").write_text(json.dumps({"inputs": a.inputs, "n_in": int(X.shape[1]), "H": H}))
  predict(net, a, dev, out)
  print("saved", out)


if __name__ == "__main__":
  main()
