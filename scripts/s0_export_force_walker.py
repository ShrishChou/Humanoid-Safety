"""Export the compliance-trained walker's actor (C3) to numpy for the CPU harness (hsafe.s0.ForceWalker).

    .venv/bin/python scripts/s0_export_force_walker.py [checkpoint.pt] [out.npz]
"""
import sys
from pathlib import Path

import numpy as np
import torch

LOGS = Path.home() / "G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach"
ck = Path(sys.argv[1]) if len(sys.argv) > 1 else LOGS / "2026-12-04_20-11-35_compliance-c3c-seed0/model_2999.pt"
out = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).resolve().parents[1] / "models/force_walker_c3.npz"
sd = torch.load(ck, map_location="cpu", weights_only=False)["actor_state_dict"]
arr = {"mean": sd["obs_normalizer._mean"][0].numpy().astype(np.float64),
       "std": sd["obs_normalizer._std"][0].numpy().astype(np.float64),
       "source": np.array(str(ck))}
for j in range(4):
  arr[f"w{j}"] = sd[f"mlp.{2 * j}.weight"].numpy().astype(np.float64)
  arr[f"b{j}"] = sd[f"mlp.{2 * j}.bias"].numpy().astype(np.float64)
out.parent.mkdir(parents=True, exist_ok=True)
np.savez(out, **arr)
print("wrote", out, {k: v.shape for k, v in arr.items()})
