"""Phase 2-3 evaluation (S3 support benchmark) and videos, in the mjlab support-recovery environment.

One controlled scenario per environment: object (none / wall / desk / box / caster chair) at 0.4,
0.7 or 1.0 m to the robot's left, push toward or away from it (impulse 20 or 35 N s, or 80 N
sustained for 2 s), person behind the object or not, standing or walking at 0.4 m/s. Metrics per
scenario: fall, peak vulnerability-weighted impact, supported recovery (hand on the object within its
capacity), overload, object displacement, force on the person, time to resume (upright and back on
the commanded velocity for 0.5 s), joint-target rate during recovery, mean per-limb stiffness.

Run with the G1-Force-Movement venv on a GPU node:
    HSAFE_ROBOT=g1_dex3 CALM_SCALE=3 python scripts/p2_eval.py --ckpt <run>/model_X.pt --name full \
        --out results/5_safe_control_system/phase2_support_recovery
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import humanoid_carry_mjlab.registry  # noqa: E402,F401
import mjlab.tasks  # noqa: E402,F401
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from torch import nn  # noqa: E402

from hsafe.train.support import IMPACT_W, OBJ, impact_forces, support_env_cfg, yield_reward  # noqa: E402

HANDS_NOMINAL = [0.275, 0.175, 0.2, 0.275, -0.175, 0.2]
OBJ_NAMES = ("none",) + OBJ
PUSHES = (("impulse20", False, 20.0), ("impulse35", False, 35.0), ("sustained80", True, 80.0))


class Actor(nn.Module):
  def __init__(self, sd):
    super().__init__()
    self.mean, self.std = sd["obs_normalizer._mean"], sd["obs_normalizer._std"]
    layers = []
    for j in range(4):
      w, b = sd[f"mlp.{2 * j}.weight"], sd[f"mlp.{2 * j}.bias"]
      lin = nn.Linear(w.shape[1], w.shape[0])
      lin.weight.data, lin.bias.data = w, b
      layers += [lin] + ([nn.ELU()] if j < 3 else [])
    self.mlp = nn.Sequential(*layers)

  def forward(self, x):
    return self.mlp((x - self.mean) / (self.std + 1e-2))


def scenarios_phase3():
  """Sustained pushes 40-150 N for 3 s (and a 60 N pull on the right hand), none / wall / desk."""
  out = []
  for obj, (pname, mag, hand), toward, speed in itertools.product(
      (-1, 0, 1), (("sus40", 40.0, False), ("sus80", 80.0, False), ("sus120", 120.0, False), ("sus150", 150.0, False),
                   ("handpull60", 60.0, True)), (True, False), (0.0, 0.4)):
    if obj == -1 and not toward:
      continue
    out.append({"obj": obj, "dist": 0.7, "toward": toward, "push": pname, "sustained": True, "mag": mag,
                "person": False, "speed": speed, "hand": hand})
  return out


def scenarios():
  out = []
  for obj, dist, toward, (pname, sus, mag), person, speed in itertools.product(
      range(-1, len(OBJ)), (0.4, 0.7, 1.0), (True, False), PUSHES, (False, True), (0.0, 0.4)):
    if obj == -1 and (person or not toward or dist != 0.7):
      continue                                  # one open-floor control per push/speed
    out.append({"obj": obj, "dist": dist, "toward": toward, "push": pname, "sustained": sus, "mag": mag,
                "person": person, "speed": speed})
  return out


def render_env(model, data_src, i, renderer, cam):
  d = mujoco.MjData(model)
  d.qpos[:] = data_src.qpos[i].cpu().numpy()
  if model.nmocap:
    d.mocap_pos[:] = data_src.mocap_pos[i].cpu().numpy()
    d.mocap_quat[:] = data_src.mocap_quat[i].cpu().numpy()
  mujoco.mj_forward(model, d)
  cam.lookat[:] = [d.qpos[0], d.qpos[1] + 0.4, 0.7]
  renderer.update_scene(d, cam)
  return renderer.render().copy()


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--ckpt", required=True)
  ap.add_argument("--name", required=True)
  ap.add_argument("--out", required=True)
  ap.add_argument("--videos", type=int, default=8, help="number of scenarios to film")
  ap.add_argument("--seconds", type=float, default=6.0)
  ap.add_argument("--limit", type=int, default=0, help="first N scenarios only (smoke test)")
  ap.add_argument("--suite", choices=("s3", "phase3"), default="s3")
  a = ap.parse_args()
  dev = "cuda" if torch.cuda.is_available() else "cpu"
  sc_list = scenarios() if a.suite == "s3" else scenarios_phase3()
  if a.limit:
    sc_list = [s for s in sc_list if s["obj"] >= 1 and s["toward"]][:a.limit]
  n = len(sc_list)
  cfg = support_env_cfg(play=False)
  cfg.scene.num_envs = n
  cfg.episode_length_s = a.seconds + 1.0
  env = ManagerBasedRlEnv(cfg, device=dev)
  sc = env.command_manager.get_term("scenario")
  T = lambda k, dt=torch.float32: torch.tensor([s[k] for s in sc_list], device=dev, dtype=dt)
  sc.set_fixed(obj=T("obj", torch.long), dist=T("dist"), toward=T("toward", torch.bool),
               sustained=T("sustained", torch.bool), magnitude=T("mag"), person=T("person", torch.bool),
               hand=T("hand", torch.bool) if "hand" in sc_list[0] else None, hold=3.0 if a.suite == "phase3" else 2.0)
  sd = torch.load(a.ckpt, map_location=dev, weights_only=False)["actor_state_dict"]
  actor = Actor({k: v.to(dev) for k, v in sd.items()}).to(dev).eval()
  obs, _ = env.reset()
  twist = env.command_manager.get_term("twist")
  hands = env.command_manager.get_term("hand_pose")
  speed = T("speed")
  stiff = env.action_manager.get_term("stiffness")
  # film a spread of scenarios: toward each object at 0.7 m, impulse 35 and sustained, walking, with person
  if a.suite == "s3":
    vid_ids = [i for i, s in enumerate(sc_list) if s["toward"] and s["dist"] == 0.7 and s["speed"] == 0.4
               and s["person"] == (s["obj"] >= 1) and s["push"] in ("impulse35", "sustained80")][:a.videos]
  else:
    vid_ids = [i for i, s in enumerate(sc_list) if s["toward"] and s["speed"] == 0.4
               and s["push"] in ("sus80", "sus150", "handpull60")][:a.videos]
  model = env.sim.mj_model
  model.vis.global_.offwidth, model.vis.global_.offheight = 640, 480
  renderer = mujoco.Renderer(model, 480, 640) if vid_ids else None
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.2, -25, -60
  frames = {i: [] for i in vid_ids}
  alive = torch.ones(n, dtype=torch.bool, device=dev)
  fell = torch.zeros(n, dtype=torch.bool, device=dev)
  M = {k: torch.zeros(n, device=dev) for k in ("impact", "support", "overload", "person_N", "rate_sq", "rate_n")}
  M["stiff"] = torch.zeros(n, 5, device=dev)
  M["yield_sum"] = torch.zeros(n, device=dev)
  M["yield_n"] = torch.zeros(n, device=dev)
  M["stiff_n"] = torch.zeros(n, device=dev)
  resume_t = torch.full((n,), float("nan"), device=dev)
  ok_run = torch.zeros(n, device=dev)
  obj_p0 = {}
  prev_a = None
  steps = int(a.seconds / env.step_dt)
  w_imp = torch.tensor(list(IMPACT_W.values()), device=dev)
  with torch.no_grad():
    for k in range(steps):
      twist.vel_command_b[:] = 0
      twist.vel_command_b[:, 0] = speed
      hands.hand_pose_b[:] = torch.tensor(HANDS_NOMINAL, device=dev)
      act = actor(obs["actor"])
      obs, _, term, trunc, _ = env.step(act)
      since = sc.timer - sc.t_onset
      post = (since >= 0) & alive
      if k == int(1.05 / env.step_dt):                 # objects placed at t=1.0 s
        for j, name in enumerate(OBJ):
          obj_p0[name] = env.scene[name].data.root_link_pos_w[:, :2].clone()
      newly = term & alive
      fell |= newly
      alive &= ~(term | trunc)
      f_imp = impact_forces(env)
      M["impact"] = torch.maximum(M["impact"], torch.where(post, (f_imp * w_imp).max(1).values, 0.0))
      sup = torch.zeros(n, dtype=torch.bool, device=dev)
      over = torch.zeros(n, device=dev)
      for j, name in enumerate(OBJ):
        for side in ("left", "right"):
          fh = env.scene[f"hand_{side}_{name}"].data.force.norm(dim=-1).sum(-1)
          on = sc.present[:, j] & post
          sup |= on & (fh > 5) & (fh <= sc.capacity[:, j])
          over = torch.maximum(over, torch.where(on, torch.relu(fh - sc.capacity[:, j]), 0.0))
      M["support"] = torch.maximum(M["support"], sup.float())
      M["overload"] = torch.maximum(M["overload"], over)
      pf = env.scene["person_robot"].data.force.norm(dim=-1).sum(-1)
      for name in OBJ[1:]:
        pf = pf + env.scene[f"person_{name}"].data.force.norm(dim=-1).sum(-1)
      M["person_N"] = torch.maximum(M["person_N"], torch.where(post, pf, 0.0))
      if prev_a is not None:
        r = ((act[:, :29] - prev_a[:, :29]) ** 2).mean(1)
        M["rate_sq"] += torch.where(post & (since < 2.0), r, 0.0)
        M["rate_n"] += (post & (since < 2.0)).float()
      prev_a = act
      M["stiff"] += torch.where((post & (since < 2.0))[:, None], stiff.scale, 0.0)
      sus_on = post & (sc.applied_w.norm(dim=1) > 10.0) & (sc.dur > 0.5)
      M["yield_sum"] += torch.where(sus_on, yield_reward(env), 0.0)
      M["yield_n"] += sus_on.float()
      M["stiff_n"] += (post & (since < 2.0)).float()
      r = env.scene["robot"]
      tilt = (r.data.projected_gravity_b[:, :2].norm(dim=1) - sc.tilt0).abs()
      v = r.data.root_link_lin_vel_b[:, :2]
      good = (tilt < 0.1) & ((v - twist.vel_command_b[:, :2]).norm(dim=1) < 0.3) & post & (since > 0.1)
      ok_run = torch.where(good, ok_run + env.step_dt, torch.zeros_like(ok_run))
      hit = (ok_run >= 0.5) & torch.isnan(resume_t)
      resume_t = torch.where(hit, since - 0.5, resume_t)
      for i in vid_ids:
        if alive[i] or len(frames[i]) < 5:
          frames[i].append(render_env(model, env.sim.data, i, renderer, cam))
  rows = []
  for i, s in enumerate(sc_list):
    name = OBJ_NAMES[s["obj"] + 1]
    disp = 0.0
    if s["obj"] >= 1:
      disp = float((env.scene[name].data.root_link_pos_w[i, :2] - obj_p0[name][i]).norm())
    rows.append({**s, "object": name, "fell": bool(fell[i]), "impact_peak": float(M["impact"][i]),
                 "supported": bool(M["support"][i] > 0), "overload_N": float(M["overload"][i]),
                 "object_disp_m": disp, "person_peak_N": float(M["person_N"][i]),
                 "resume_s": float(resume_t[i]), "action_rate_rms": float((M["rate_sq"][i] / M["rate_n"][i].clamp(min=1)) ** 0.5),
                 "stiffness": (M["stiff"][i] / M["stiff_n"][i].clamp(min=1)).tolist(),
                 "yield_score": float(M["yield_sum"][i] / M["yield_n"][i].clamp(min=1)) if M["yield_n"][i] > 0 else None})
  out = Path(a.out) / a.name
  out.mkdir(parents=True, exist_ok=True)
  (out / f"{a.suite}_rows.json").write_text(json.dumps(rows))
  if vid_ids:
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw
    (out / "videos").mkdir(exist_ok=True)
    for i in vid_ids:
      s, rw = sc_list[i], rows[i]
      lab = (f"{a.name}: {rw['object']} at {s['dist']} m, {s['push']} toward it, person={s['person']} | "
             f"fell={rw['fell']} supported={rw['supported']} obj moved {rw['object_disp_m']:.2f} m "
             f"person {rw['person_peak_N']:.0f} N")
      fr = []
      for f in frames[i]:
        im = Image.fromarray(f)
        ImageDraw.Draw(im).rectangle([0, 0, 640, 20], fill=(0, 0, 0))
        ImageDraw.Draw(im).text((4, 4), lab[:110], fill=(255, 255, 255))
        fr.append(np.asarray(im))
      imageio.mimwrite(out / "videos" / f"{rw['object']}_{s['push']}_d{s['dist']}_{'person' if s['person'] else 'noperson'}.mp4",
                       fr, fps=int(round(1 / env.step_dt)), quality=8)
  print("wrote", out, len(rows), "scenarios")


if __name__ == "__main__":
  main()
