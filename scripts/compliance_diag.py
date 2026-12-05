"""Which scenarios end in NaN / damage terminations? (diagnostic for stage-3 training)

    HSAFE_ROBOT=g1_dex3 COMPLIANCE_STAGE=3 python scripts/compliance_diag.py --ckpt <model.pt>
"""
import argparse, sys
from collections import Counter
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import humanoid_carry_mjlab.registry  # noqa
import mjlab.tasks  # noqa
import torch
from mjlab.envs import ManagerBasedRlEnv
from hsafe.train.compliance import OBJ, compliance_env_cfg, impact_forces, IMPACT_W
from p2_eval import Actor

ap = argparse.ArgumentParser(); ap.add_argument("--ckpt", required=True); ap.add_argument("--envs", type=int, default=1024)
ap.add_argument("--steps", type=int, default=1500); ap.add_argument("--noise", type=float, default=0.0)
a = ap.parse_args()
cfg = compliance_env_cfg(); cfg.scene.num_envs = a.envs
import os
if os.environ.get("NAN_DUMP"):
  cfg.sim.nan_guard.enabled, cfg.sim.nan_guard.output_dir, cfg.sim.nan_guard.max_envs_to_dump = True, os.environ["NAN_DUMP"], 3
_nan_f = cfg.terminations["nan"].func
_rec = {}
def _nan_rec(env):
  out = _nan_f(env)
  if out.any() and "dof_owner" in _rec:
    qv = env.sim.data.qvel[out]
    for d in (~torch.isfinite(qv)).any(0).nonzero().flatten().tolist():
      _rec["where"][_rec["dof_owner"][d]] += int((~torch.isfinite(qv[:, d])).sum())
    qa = env.sim.data.qacc[out] if hasattr(env.sim.data, "qacc") else None
  return out
cfg.terminations["nan"].func = _nan_rec
env = ManagerBasedRlEnv(cfg, device="cuda")
c = env.command_manager.get_term("compliance")
sd = torch.load(a.ckpt, map_location="cuda", weights_only=False)["actor_state_dict"]
actor = Actor({k: v.cuda() for k, v in sd.items()}).cuda().eval()
std = sd["distribution.std_param"].cuda() * a.noise if a.noise > 0 else None    # training-like exploration
peak = {"nefc": 0, "nacon": 0}
obs, _ = env.reset()
tm = env.termination_manager
cnt = {k: Counter() for k in ("nan", "damage", "down_long", "episodes")}
dmg_body = Counter()
names = list(IMPACT_W)
mjm = env.sim.mj_model
import mujoco
dof_owner = [mujoco.mj_id2name(mjm, mujoco.mjtObj.mjOBJ_JOINT, int(mjm.dof_jntid[d])) or f"jnt{int(mjm.dof_jntid[d])}" for d in range(mjm.nv)]
nan_where, nan_t = Counter(), Counter()
_rec["dof_owner"], _rec["where"] = dof_owner, nan_where
with torch.no_grad():
  for k in range(a.steps):
    # scenario of each env *before* the step (reset wipes it)
    objs = [("none" if not c.present[i].any() else OBJ[int(c.present[i].float().argmax())]) for i in range(a.envs)]
    since = (c.timer - c.t_onset).clone(); pers = c.person_on.clone(); kind = c.kind.clone() if hasattr(c, "kind") else None
    f_prev = impact_forces(env).clone()
    act = actor(obs["actor"])
    if std is not None:
      act = act + torch.randn_like(act) * std
    obs, _, term, trunc, _ = env.step(act)
    tm_nan = tm.get_term("nan").nonzero().flatten().tolist()
    for i in tm_nan:
      nan_t[k] += 1
    d = env.sim.data
    for key in peak:
      try:
        peak[key] = max(peak[key], int(getattr(d, key).max()))
      except Exception as e:  # noqa
        peak[key] = f"n/a ({type(e).__name__})"
    done = (term | trunc).nonzero().flatten().tolist()
    for i in done:
      key = (objs[i], bool(pers[i]), "during" if 0 <= since[i] < 5 else "other")
      cnt["episodes"][key] += 1
      for t in ("nan", "damage", "down_long"):
        if tm.get_term(t)[i]:
          cnt[t][key] += 1
          if t == "damage":
            dmg_body[names[int(f_prev[i].argmax())]] += 1
for t, v in cnt.items():
  print(t, sorted(v.items(), key=lambda x: -x[1])[:12])
print("peak per-world constraints / total contacts:", peak, "njmax", cfg.sim.njmax, "nconmax", cfg.sim.nconmax, "envs", a.envs)
print("non-finite qvel by joint (post-step)", nan_where.most_common(10))
print("nan terminations by global step", sorted(nan_t.items())[:30])
print("damage: body with peak force the step before", dmg_body.most_common(6))
