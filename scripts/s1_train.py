"""Train the supervisor's outcome predictor on results/2_person_avoidance/supervisor/data and report held-out decision quality.

    uv run python scripts/s1_train.py --data results/2_person_avoidance/supervisor/data --heldout results/2_person_avoidance/supervisor/data_heldout --out results/2_person_avoidance/supervisor/model
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import numpy as np
import torch
from torch import nn

from hsafe.supervisor import CMD_NAMES, OutcomeNet, Supervisor


def load(d: Path):
  zs = [np.load(p) for p in sorted(d.glob("*.npz"))]
  return (np.concatenate([z["F"] for z in zs]), np.concatenate([z["Y"] for z in zs]),
          np.concatenate([z["M"] for z in zs]))


def tensors(F, Y):
  n, k = Y.shape[:2]
  f = torch.as_tensor(np.repeat(F, k, 0), dtype=torch.float32)
  c = torch.eye(k).repeat(n, 1)
  y = torch.as_tensor(Y.reshape(n * k, -1), dtype=torch.float32)
  return f, c, y


def loss_fn(out, y):
  bce = nn.functional.binary_cross_entropy_with_logits
  return (bce(out[:, 0], y[:, 0]) + bce(out[:, 2], y[:, 2])
          + nn.functional.mse_loss(out[:, 1], torch.log1p(y[:, 1])) / 4.0)


def true_cost(Y, fall_cost=2000.0):
  return Y[..., 0] * fall_cost + Y[..., 1]


def decision_report(sup: Supervisor, F, Y, label: str) -> dict:
  n = len(F)
  pick = np.array([CMD_NAMES.index(sup.choose(f)) for f in F])
  cost = true_cost(Y)
  nom = cost[:, 0]
  chosen = cost[np.arange(n), pick]
  oracle = cost.min(1)
  peak = Y[..., 1]
  fell = Y[..., 0]
  rep = {"states": n}
  for name, idx in (("nominal", np.zeros(n, int)), ("supervisor", pick), ("oracle", cost.argmin(1))):
    pk, fl = peak[np.arange(n), idx], fell[np.arange(n), idx]
    rep[name] = {"falls": int(fl.sum()), ">140N_or_fall": int(((pk > 140) | (fl > 0)).sum()),
                 ">280N_or_fall": int(((pk > 280) | (fl > 0)).sum()), "contact": int((pk > 1).sum())}
  need = nom > 1.0
  rep["interventions"] = int((pick != 0).sum())
  rep["needless_interventions"] = int(((pick != 0) & ~need).sum())
  rep["harmful_interventions"] = int((chosen > nom + 1.0).sum())
  rep["cost_gap_closed"] = float((nom - chosen).sum() / max((nom - oracle).sum(), 1e-9))
  print(f"\n== {label}: {n} states")
  for k in ("nominal", "supervisor", "oracle"):
    print(f"  {k:10s} {rep[k]}")
  print(f"  interventions {rep['interventions']} (needless {rep['needless_interventions']}, "
        f"made it worse {rep['harmful_interventions']}); oracle cost gap closed {rep['cost_gap_closed']:.2f}")
  return rep


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--data", nargs="+", default=["results/2_person_avoidance/supervisor/data"])
  ap.add_argument("--heldout", default="results/2_person_avoidance/supervisor/data_heldout")
  ap.add_argument("--out", default="results/2_person_avoidance/supervisor/model")
  ap.add_argument("--epochs", type=int, default=80)
  ap.add_argument("--ensemble", type=int, default=5)
  a = ap.parse_args()
  torch.manual_seed(0)
  torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", "4")))
  parts = [load(Path(d)) for d in a.data]
  F, Y, M = (np.concatenate([p[i] for p in parts]) for i in range(3))
  rng = np.random.default_rng(0)
  idx = rng.permutation(len(F))
  nv = len(F) // 10
  va, tr = idx[:nv], idx[nv:]
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  nets = []
  for m_i in range(a.ensemble):
    torch.manual_seed(m_i)
    net = OutcomeNet()
    net.mu.copy_(torch.as_tensor(F[tr].mean(0)))
    net.sd.copy_(torch.as_tensor(F[tr].std(0) + 1e-3))
    ftr, ctr, ytr = tensors(F[tr], Y[tr])
    fva, cva, yva = tensors(F[va], Y[va])
    opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    best, best_sd = 1e9, None
    for ep in range(a.epochs):
      net.train()
      perm = torch.randperm(len(ftr))
      for b in range(0, len(perm), 1024):
        j = perm[b:b + 1024]
        loss = loss_fn(net(ftr[j], ctr[j]), ytr[j])
        opt.zero_grad()
        loss.backward()
        opt.step()
      sched.step()
      net.eval()
      with torch.no_grad():
        vl = float(loss_fn(net(fva, cva), yva))
      if vl < best:
        best, best_sd = vl, {k: v.clone() for k, v in net.state_dict().items()}
      if ep % 10 == 0 or ep == a.epochs - 1:
        print(f"epoch {ep:3d} val loss {vl:.4f}", flush=True)
    net.load_state_dict(best_sd)
    torch.save(net.state_dict(), out / f"outcome_net_{m_i}.pt")
    nets.append(net)
  for f in out.glob("outcome_net.pt"):
    f.unlink()
  sup = Supervisor(nets)
  reps = {"val": decision_report(sup, F[va], Y[va], "validation (same distribution)")}
  if Path(a.heldout).exists():
    Fh, Yh, _ = load(Path(a.heldout))
    for margin in (0.0, 25.0, 50.0, 100.0):
      for caution in (0.0, 1.0):
        sup.margin_N, sup.caution = margin, caution
        reps[f"heldout_m{margin:.0f}_c{caution:.0f}"] = decision_report(
          sup, Fh, Yh, f"held-out seeds, margin {margin:.0f} N, caution {caution:.0f}")
  (out / "report.json").write_text(json.dumps(reps, indent=1))


if __name__ == "__main__":
  main()
