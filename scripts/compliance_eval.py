"""Compliance benchmark + videos (mjlab, Humanoid-Compliance task), in safety-priority order.

One fixed scenario per environment: impedance K in {0 (admittance), 100, 300} N/m (critically
damped, D = 150 N s/m for K = 0), one disturbance at 1.5 s (torso impulse 20 / 35 N s, torso push
60 / 120 N for 3 s, right-hand pull 40 N for 3 s) toward the robot's left / front / back, standing or
walking at 0.4 m/s. Stage >= 2 adds a support in the push direction 0.5 m away (none / wall / desk;
stage 3 also box / caster chair, with a person behind the movable ones).

Metrics (people > robot > task):
  person_N          peak force on the person, direct or via an object        (stage 3)
  damage, down      damage event (hard hit on pelvis/torso, torso on ground); went down (soft)
  impact_peak       vulnerability-weighted peak contact force on non-foot bodies
  offset_err_m      RMS of (actual offset from the task path - admittance reference) while disturbed
  peak_ref_m, peak_act_m   how far the reference / the robot gave way
  action_rate       RMS joint-target change while disturbed (smoothness); rate_legs / rate_waist / rate_arms split it
  supported, settle_speed, object_moved_m, overload_N   (stage >= 2)

    HSAFE_ROBOT=g1_dex3 CALM_SCALE=3 COMPLIANCE_STAGE=1 python scripts/compliance_eval.py --ckpt <model.pt> --name c1
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import humanoid_carry_mjlab.registry  # noqa: E402,F401
import mjlab.tasks  # noqa: E402,F401
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402

from hsafe.train.compliance import (IMPACT_W, OBJ, ROBOT_MASS, compliance_env_cfg, damage,  # noqa: E402
                                    impact_forces)
from p2_eval import Actor, render_env  # noqa: E402

DIST = {"impulse20": (0, 20.0), "impulse35": (0, 35.0), "push60": (1, 60.0), "push120": (1, 120.0), "handpull40": (2, 40.0)}
DIRS = {"left": math.pi / 2, "front": 0.0, "back": math.pi}


def scenarios(stage: int):
  objs = [-1] if stage == 1 else ([-1, 0, 1] if stage == 2 else [-1, 0, 1, 2, 3])
  out = []
  for K, (dname, (kind, mag)), (dirn, ang), speed, obj in itertools.product(
      (0.0, 100.0, 300.0), DIST.items(), DIRS.items(), (0.0, 0.4), objs):
    if stage >= 2 and dirn != "left":
      continue                                   # supports: one direction is enough
    D = 150.0 if K == 0 else 2 * math.sqrt(K * ROBOT_MASS)
    out.append({"K": K, "D": D, "disturbance": dname, "kind": kind, "mag": mag, "dir": dirn, "ang": ang,
                "speed": speed, "obj": obj, "dist": 0.5, "person": stage >= 3 and obj >= 2})
  return out


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--ckpt", required=True)
  ap.add_argument("--name", required=True)
  ap.add_argument("--out", default=None)
  ap.add_argument("--videos", type=int, default=8)
  ap.add_argument("--seconds", type=float, default=7.0)
  a = ap.parse_args()
  stage = int(os.environ.get("COMPLIANCE_STAGE", "1"))
  out = Path(a.out or f"results/5_safe_control_system/compliance_stage{stage}") / a.name
  dev = "cuda" if torch.cuda.is_available() else "cpu"
  sc_list = scenarios(stage)
  n = len(sc_list)
  cfg = compliance_env_cfg()
  cfg.scene.num_envs = n
  cfg.episode_length_s = a.seconds + 2.0
  env = ManagerBasedRlEnv(cfg, device=dev)
  c = env.command_manager.get_term("compliance")
  T = lambda k, dt=torch.float32: torch.tensor([s[k] for s in sc_list], device=dev, dtype=dt)
  c.set_fixed(K=T("K"), D=T("D"), kind=T("kind", torch.long), mag=T("mag"), ang=T("ang"), v_task=T("speed"),
              obj=T("obj", torch.long) if stage >= 2 else None, dist=T("dist") if stage >= 2 else None,
              person=T("person", torch.bool) if stage >= 3 else None)
  sd = torch.load(a.ckpt, map_location=dev, weights_only=False)["actor_state_dict"]
  actor = Actor({k: v.to(dev) for k, v in sd.items()}).to(dev).eval()
  obs, _ = env.reset()
  hands = env.command_manager.get_term("hand_pose")
  pick = {("impulse35", "left"), ("push120", "left"), ("handpull40", "front"), ("push60", "front")}
  vid_ids = [i for i, s in enumerate(sc_list) if (s["disturbance"], s["dir"]) in pick and s["speed"] == 0.4
             and s["K"] in (0.0, 300.0) and (stage == 1 or s["obj"] >= 0)][:a.videos]
  model = env.sim.mj_model
  model.vis.global_.offwidth, model.vis.global_.offheight = 640, 480
  renderer = mujoco.Renderer(model, 480, 640) if vid_ids else None
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.4, -25, -60
  frames = {i: [] for i in vid_ids}
  alive = torch.ones(n, dtype=torch.bool, device=dev)
  z = lambda: torch.zeros(n, device=dev)
  M = {k: z() for k in ("damage", "down", "impact", "err_sq", "err_n", "peak_ref", "peak_act", "rate_sq", "rate_n",
                        "supported", "settle_v", "settle_n", "person", "overload",
                        "rate_legs", "rate_waist", "rate_arms")}
  GROUPS = {"rate_legs": slice(0, 12), "rate_waist": slice(12, 15), "rate_arms": slice(15, 29)}  # G1 joint order
  obj_p0 = {}
  prev = None
  w_imp = torch.tensor(list(IMPACT_W.values()), device=dev)
  with torch.no_grad():
    for k in range(int(a.seconds / env.step_dt)):
      act = actor(obs["actor"])
      obs, _, term, trunc, _ = env.step(act)
      since = c.timer - c.t_onset
      win = (since >= 0) & (since < c.dur + 2.0) & alive
      if stage >= 2 and k == int(1.55 / env.step_dt):
        for o in OBJ:
          obj_p0[o] = env.scene[o].data.root_link_pos_w[:, :2].clone()
      M["damage"] = torch.maximum(M["damage"], damage(env) * alive)
      M["down"] = torch.maximum(M["down"], (env.scene["robot"].data.root_link_pos_w[:, 2] < 0.45).float() * alive)
      M["impact"] = torch.maximum(M["impact"], torch.where(win, (impact_forces(env) * w_imp).max(1).values, 0.0))
      err = (c.x_act - c.x_ref).norm(dim=1)
      M["err_sq"] += torch.where(win, err ** 2, 0.0)
      M["err_n"] += win.float()
      M["peak_ref"] = torch.maximum(M["peak_ref"], torch.where(win, c.x_ref.norm(dim=1), 0.0))
      M["peak_act"] = torch.maximum(M["peak_act"], torch.where(win, c.x_act.norm(dim=1), 0.0))
      if prev is not None:
        M["rate_sq"] += torch.where(win, ((act[:, :29] - prev[:, :29]) ** 2).mean(1), 0.0)
        M["rate_n"] += win.float()
        for g, sl in GROUPS.items():
          M[g] += torch.where(win, ((act[:, sl] - prev[:, sl]) ** 2).mean(1), 0.0)
      prev = act
      if stage >= 2:
        M["supported"] = torch.maximum(M["supported"], c.supported.float() * alive)
        v = env.scene["robot"].data.root_link_lin_vel_w[:, :2].norm(dim=1)
        M["settle_v"] += torch.where(c.supported & win, v, 0.0)
        M["settle_n"] += (c.supported & win).float()
        for j, o in enumerate(OBJ):
          f = env.scene[f"body_{o}"].data.force.norm(dim=-1).sum(-1)
          M["overload"] = torch.maximum(M["overload"], torch.where(c.present[:, j] & win, torch.relu(f - c.capacity[:, j]), 0.0))
      if stage >= 3:
        pf = env.scene["person_robot"].data.force.norm(dim=-1).sum(-1)
        for o in OBJ[2:]:
          pf = pf + env.scene[f"person_{o}"].data.force.norm(dim=-1).sum(-1)
        M["person"] = torch.maximum(M["person"], torch.where(win, pf, 0.0))
      alive &= ~(term | trunc)
      hands.hand_pose_b[:] = torch.tensor([0.275, 0.175, 0.2, 0.275, -0.175, 0.2], device=dev)
      for i in vid_ids:
        if alive[i] or len(frames[i]) < 5:
          frames[i].append(render_env(model, env.sim.data, i, renderer, cam))
  rows = []
  for i, s in enumerate(sc_list):
    moved = 0.0
    if stage >= 2 and s["obj"] >= 1:
      o = OBJ[s["obj"]]
      moved = float((env.scene[o].data.root_link_pos_w[i, :2] - obj_p0[o][i]).norm())
    rows.append({**s, "damage": bool(M["damage"][i] > 0), "down": bool(M["down"][i] > 0), "impact_peak": float(M["impact"][i]),
                 "offset_err_m": float((M["err_sq"][i] / M["err_n"][i].clamp(min=1)) ** 0.5),
                 "peak_ref_m": float(M["peak_ref"][i]), "peak_act_m": float(M["peak_act"][i]),
                 "action_rate": float((M["rate_sq"][i] / M["rate_n"][i].clamp(min=1)) ** 0.5),
                 **{g: float((M[g][i] / M["rate_n"][i].clamp(min=1)) ** 0.5) for g in GROUPS},
                 "supported": bool(M["supported"][i] > 0),
                 "settle_speed": float(M["settle_v"][i] / M["settle_n"][i]) if M["settle_n"][i] > 0 else None,
                 "object_moved_m": moved if moved < 10 else None, "overload_N": float(M["overload"][i]),
                 "person_N": float(M["person"][i])})
  out.mkdir(parents=True, exist_ok=True)
  (out / "rows.json").write_text(json.dumps(rows))
  if vid_ids:
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw
    (out / "videos").mkdir(exist_ok=True)
    for i in vid_ids:
      s, rw = sc_list[i], rows[i]
      objn = "none" if s["obj"] < 0 else OBJ[s["obj"]]
      lab = (f"{a.name} K={s['K']:.0f} {s['disturbance']} {s['dir']} obj={objn} | give ref {rw['peak_ref_m']:.2f} m "
             f"act {rw['peak_act_m']:.2f} m err {rw['offset_err_m']:.2f} | down={rw['down']} damage={rw['damage']}")
      fr = []
      for f in frames[i]:
        im = Image.fromarray(f)
        ImageDraw.Draw(im).rectangle([0, 0, 640, 20], fill=(0, 0, 0))
        ImageDraw.Draw(im).text((4, 4), lab[:115], fill=(255, 255, 255))
        fr.append(np.asarray(im))
      imageio.mimwrite(out / "videos" / f"K{s['K']:.0f}_{s['disturbance']}_{s['dir']}_{objn}_v{s['speed']}.mp4",
                       fr, fps=int(round(1 / env.step_dt)), quality=8)
  print("wrote", out, n, "scenarios")


if __name__ == "__main__":
  main()
