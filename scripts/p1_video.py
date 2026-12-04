"""Phase 1 videos: true vs estimated external force on a walking G1, drawn as arrows.

Green = true external force (at its application point), red = improved momentum observer (v2:
noise-whitened isolation, footstep gating, persistence, Kalman; nominal noise) at the contact point it
isolated, blue = learned estimator (total force, at the chest) with its predicted type. The banner
shows when the fused detector fires (observer >= 35 N or learned P(disturbance) >= 0.999). Five scripted episodes: chest impulse, sustained pelvis
push, hand load, walking into a desk, slip.

    MUJOCO_GL=egl python scripts/p1_video.py --walker <onnx> [--learned <dir>] --out <dir>/videos
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from p1_dataset import TYPES, Noise, scene  # noqa: E402

from hsafe.observer import CANDIDATES, ObserverV2  # noqa: E402
from hsafe.sim import G1Sim, ProfiledForce, Push  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402

W, H = 800, 600
SCALE = 0.006            # m per N for arrows


def arrow(scn, start, vec, rgba, width=0.02):
  if np.linalg.norm(vec) < 1.0 or scn.ngeom >= scn.maxgeom:
    return
  g = scn.geoms[scn.ngeom]
  mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9), np.asarray(rgba, np.float32))
  mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, width, np.asarray(start, float),
                       np.asarray(start, float) + np.asarray(vec, float) * SCALE)
  scn.ngeom += 1


class Learned:
  def __init__(self, d: Path):
    import torch
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from p1_learn import H, Estimator
    cfg = json.loads((d / "config.json").read_text())
    sd = torch.load(d / "estimator.pt", map_location="cpu")
    self.net = Estimator(cfg["n_in"], sd["mu"].numpy(), sd["sd"].numpy())
    self.net.load_state_dict(sd)
    self.net.eval()
    self.H, self.inputs, self.hist, self.torch = H, cfg["inputs"], [], torch

  def __call__(self, x):
    self.hist.append(x.astype(np.float32))
    if len(self.hist) < self.H:
      return np.zeros(3), "none", 0.0
    self.hist = self.hist[-self.H:]
    with self.torch.no_grad():
      f, t, _ = self.net(self.torch.as_tensor(np.stack(self.hist))[None])
    pr = self.torch.softmax(t[0], 0)
    return f[0].sum(0).numpy(), TYPES[int(pr.argmax())], float(1 - pr[0])


def episode(walker, kind: str, learned_dir: Path | None, rng):
  sim = G1Sim(walker, scene_edit=scene)
  m, d = sim.m, sim.d
  obs = ObserverV2(m)
  noise = Noise(rng, m.nv, 1.0)
  learned = Learned(learned_dir) if learned_dir else None
  sim.run(1.0)
  speed = 0.5
  sim.command((speed, 0, 0))
  t0 = sim.t + 1.5
  label = ""
  if kind == "impulse":
    sim.pushes.append(Push(t0, 0.1, (0, 250.0, 0), "torso_link", (0, 0, 0.25)))
    label = "chest impulse 25 N s"
  elif kind == "sustained":
    sim.pushes.append(ProfiledForce(t0, 2.0, (0, -80.0, 0), "pelvis", (0, 0, 0), ramp=0.3))
    label = "sustained 80 N on pelvis"
  elif kind == "hand_load":
    for sd in ("left", "right"):
      sim.pushes.append(ProfiledForce(t0, 2.0, (0, 0, -30.0), f"{sd}_wrist_yaw_link", (0.1, 0, 0), ramp=0.3))
    label = "30 N down on each hand"
  elif kind == "contact":
    gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obstacle")
    d.mocap_pos[m.body_mocapid[m.geom_bodyid[gid]]] = [d.qpos[0] + 1.6, d.qpos[1], 0]
    label = "walks into a desk"
  elif kind == "slip":
    gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "slip_patch")
    d.mocap_pos[m.body_mocapid[m.geom_bodyid[gid]]] = [d.qpos[0] + 1.3, d.qpos[1], 0]
    m.geom_friction[gid, 0] = 0.06
    label = "slip patch mu 0.06"
  mujoco.mj_forward(m, d)
  state = {"F_obs": np.zeros(3), "c": None, "F_l": np.zeros(3), "type": "none", "p": 0.0, "tick": 0}

  def hook(s):
    state["tick"] += 1
    meas = noise(s.d.qpos, s.d.qvel, s.d.qfrc_actuator)
    obs.update(meas)
    if state["tick"] % 2:
      return
    c, f, _ = obs.isolate(obs.r)
    state["F_obs"], state["c"] = f, c
    if learned is not None:
      acc = noise.acc(s.d.sensor("robot/imu_lin_acc").data.copy())
      x = np.r_[meas.qpos[7:], meas.qvel[6:], meas.tau[6:], meas.qvel[3:6], acc, s.io.projected_gravity(s.d),
                s.exec.twist, meas.qvel[:3]]
      if learned.inputs == "hybrid":
        oh = np.zeros(7)
        oh[(list(CANDIDATES).index(c) if c else -1) + 1] = 1
        x = np.r_[x, obs.r, f, oh]
      state["F_l"], state["type"], state["p"] = learned(x)
  sim.substep_hooks.append(hook)
  r = mujoco.Renderer(m, H, W)
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.0, -20, 120
  frames = []
  for k in range(int(4.5 / sim.ctrl_dt)):
    sim.step()
    pel = d.qpos[:3]
    cam.lookat[:] = [pel[0], pel[1], 0.8]
    r.update_scene(d, cam)
    scn = r.scene
    for p in sim.pushes:
      if p.active(d.time):
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/" + p.body)
        pt = d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.asarray(p.offset)
        arrow(scn, pt - p.force_at(d.time) * SCALE, p.force_at(d.time), (0.1, 0.9, 0.2, 1))
    if state["c"]:
      bname, off = CANDIDATES[state["c"]]
      b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, bname)
      pt = d.xpos[b] + d.xmat[b].reshape(3, 3) @ np.asarray(off)
      arrow(scn, pt - state["F_obs"] * SCALE, state["F_obs"], (0.95, 0.15, 0.1, 1), 0.015)
    if learned is not None:
      chest = d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")] + [0, 0, 0.3]
      arrow(scn, chest - state["F_l"] * SCALE, state["F_l"], (0.15, 0.4, 0.95, 1), 0.015)
    im = Image.fromarray(r.render())
    dr = ImageDraw.Draw(im)
    Ft = sum((p.force_at(d.time) for p in sim.pushes if p.active(d.time)), np.zeros(3))
    fired = np.linalg.norm(state["F_obs"]) >= 35.0 or state["p"] >= 0.999
    dr.rectangle([0, 0, W, 64], fill=(140, 0, 0) if fired else (0, 0, 0))
    if fired:
      dr.text((W - 160, 6), "DISTURBANCE DETECTED", fill=(255, 255, 0))
    dr.text((8, 6), f"{label}   t={d.time - t0:+.2f}s   true |F|={np.linalg.norm(Ft):5.0f} N (green)", fill=(120, 255, 140))
    dr.text((8, 24), f"observer: {np.linalg.norm(state['F_obs']):5.0f} N at {state['c'] or '-'} (red)", fill=(255, 140, 120))
    if learned is not None:
      dr.text((8, 42), f"learned: {np.linalg.norm(state['F_l']):5.0f} N, type = {state['type']} "
                       f"(P={state['p']:.3f}) (blue)", fill=(140, 170, 255))
    frames.append(np.asarray(im))
  r.close()
  return frames


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--walker", required=True)
  ap.add_argument("--learned", default=None)
  ap.add_argument("--out", required=True)
  a = ap.parse_args()
  walker = OnnxWalker(Path(a.walker))
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  for kind in ("impulse", "sustained", "hand_load", "contact", "slip"):
    frames = episode(walker, kind, Path(a.learned) if a.learned else None, np.random.default_rng(0))
    imageio.mimwrite(out / f"force_estimate_{kind}.mp4", frames, fps=50, quality=8)
    print("wrote", kind, flush=True)


if __name__ == "__main__":
  main()
