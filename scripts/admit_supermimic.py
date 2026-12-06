"""Admission replay: SuperMimic on its own model in CPU MuJoCo, one LAFAN1 clip per task, compared
with the release's published per-clip evaluation (native simulator).

    .venv/bin/python scripts/admit_supermimic.py --clip 0 --out results/7_supervisor/admission/supermimic_native
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from hsafe.controllers.supermimic import CKPT_DIR, NativeRunner  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--clip", type=int, required=True)
ap.add_argument("--out", default=None)
ap.add_argument("--model", default="native", choices=("native", "dex3"),
                help="dex3: the harness G1 + Dex3 model (embodiment shift), via SuperMimicController")
a = ap.parse_args()
a.out = a.out or f"results/7_supervisor/admission/supermimic_{a.model}"
r = NativeRunner()
t0 = time.time()
if a.model == "native":
  res = r.run_clip(a.clip)
else:
  import numpy as np
  from hsafe import s0
  from hsafe.controllers.supermimic import SuperMimicController
  from hsafe.sim import G1Sim
  from hsafe.walker import OnnxWalker
  sim = G1Sim(OnnxWalker(s0.WALKER_ONNX), scene_edit=s0.scene_edit(s0.Layout("empty"), np.zeros(2), 0.0))
  ctl = SuperMimicController(sim, r)
  sim.reset()
  ctl.start(a.clip)
  n = int(r.motion.clip_len[a.clip]) - 1
  for _ in range(n):
    sim.step()
    if ctl.terminated:
      break
  res = dict(clip=r.motion.names[a.clip], norm_return=ctl.norm_return(), failed=ctl.terminated, steps=ctl.steps,
             clip_len=int(r.motion.clip_len[a.clip]), model="harness G1 + Dex3 (embodiment shift)")
res["seconds"] = time.time() - t0
res["ms_per_step"] = 1000 * res["seconds"] / max(res["steps"], 1)
res["published"] = json.loads((CKPT_DIR / "evaluation.json").read_text())["per_clip"].get(res["clip"])
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
(out / f"clip_{a.clip:02d}.json").write_text(json.dumps(res))
print(res)
