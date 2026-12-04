"""Grow an rsl_rl checkpoint from one mjlab task's observation/action layout to another's, term by term.

Copies each observation term's input columns (and normalizer statistics) to where that term sits in
the new layout; new terms and new dims within a term get zero weights (mean 0, std 1). Output rows
of the actor are copied for the old actions; new actions get zero weights and bias (so a new
stiffness action starts at its nominal value) and `--new-std` exploration noise.

Run with the G1-Force-Movement venv, e.g. walker (calm task, Dex3) -> support-recovery task:
    HSAFE_ROBOT=g1_dex3 python scripts/grow_checkpoint.py --src <run>/model_2499.pt \
        --old-task calm --new-task support --out <newrun>/model_0.pt
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import humanoid_carry_mjlab.registry  # noqa: E402,F401
import mjlab.tasks  # noqa: E402,F401
import torch  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402


def layout(task: str):
  import os
  if task.startswith("compliance:"):                  # e.g. compliance:2 -> COMPLIANCE_STAGE=2
    os.environ["COMPLIANCE_STAGE"] = task.split(":")[1]
    task = "compliance"
  if task == "calm":
    from hsafe.train.calm import calm_env_cfg as f
  elif task == "support":
    from hsafe.train.support import support_env_cfg as f
  elif task == "compliance":
    from hsafe.train.compliance import compliance_env_cfg as f
  else:
    raise ValueError(task)
  cfg = f()
  cfg.scene.num_envs = 1
  env = ManagerBasedRlEnv(cfg, device="cpu")
  om = env.observation_manager
  out = {}
  for g in ("actor", "critic"):
    names = om.active_terms[g]
    dims = [int(torch.tensor(d).prod()) for d in om.group_obs_term_dim[g]]
    starts, s = {}, 0
    for n, d in zip(names, dims):
      starts[n] = (s, d)
      s += d
    out[g] = (starts, s)
  out["action_dim"] = env.action_manager.total_action_dim
  env.close()
  return out


def grow_inputs(W, stats, old, new):
  """W: (out, n_old) -> (out, n_new); stats: dict of (1, n) tensors."""
  (o_starts, _), (n_starts, n_tot) = old, new
  W2 = torch.zeros(W.shape[0], n_tot)
  st2 = {k: (torch.zeros(1, n_tot) if k == "_mean" else torch.ones(1, n_tot)) for k in stats}
  for name, (ns, nd) in n_starts.items():
    if name not in o_starts:
      continue
    os_, od = o_starts[name]
    d = min(od, nd)
    W2[:, ns:ns + d] = W[:, os_:os_ + d]
    for k in stats:
      st2[k][:, ns:ns + d] = stats[k][:, os_:os_ + d]
  return W2, st2


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--src", required=True)
  ap.add_argument("--old-task", default="calm")
  ap.add_argument("--new-task", default="support")
  ap.add_argument("--out", required=True)
  ap.add_argument("--new-std", type=float, default=0.3)
  a = ap.parse_args()
  old, new = layout(a.old_task), layout(a.new_task)
  ck = torch.load(a.src, map_location="cpu", weights_only=False)
  for g, key in (("actor", "actor_state_dict"), ("critic", "critic_state_dict")):
    sd = ck[key]
    stats = {k: sd[f"obs_normalizer.{k}"] for k in ("_mean", "_var", "_std")}
    W, st = grow_inputs(sd["mlp.0.weight"], stats, old[g], new[g])
    sd["mlp.0.weight"] = W
    for k, v in st.items():
      sd[f"obs_normalizer.{k}"] = v
    print(f"{g}: inputs {old[g][1]} -> {new[g][1]}")
  sd = ck["actor_state_dict"]
  na_old, na_new = old["action_dim"], new["action_dim"]
  if na_new != na_old:
    Wl, bl = sd["mlp.6.weight"], sd["mlp.6.bias"]
    W2 = torch.zeros(na_new, Wl.shape[1])
    b2 = torch.zeros(na_new)
    W2[:na_old], b2[:na_old] = Wl, bl
    sd["mlp.6.weight"], sd["mlp.6.bias"] = W2, b2
    s = sd["distribution.std_param"]
    sd["distribution.std_param"] = torch.cat([s, torch.full((na_new - na_old,), a.new_std, dtype=s.dtype)])
    print(f"actions {na_old} -> {na_new}")
  ck.pop("optimizer_state_dict", None)
  ck["iter"] = 0
  Path(a.out).parent.mkdir(parents=True, exist_ok=True)
  torch.save(ck, a.out)
  print("wrote", a.out)


if __name__ == "__main__":
  main()
