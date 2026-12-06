"""Film yield-and-resume cases side by side from the identical branch state; each replay is checked
against its benchmark row.  MUJOCO_GL=egl .venv/bin/python scripts/yr_render.py"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import imageio.v2 as imageio  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from hsafe import s0, yield_resume as yr  # noqa: E402
from hsafe.sim import G1Sim  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402
from yr_report import TEST, load  # noqa: E402

R = Path("results/6_safety_layer/yield_resume")
W, H = 480, 400
FONT = ImageFont.load_default(size=13)
PANELS = [("walk", "estimator", "ordinary walking"), ("slow:v0:h0.8", "estimator", "stop (force estimator)"),
          ("slow:v0:h0.8", "oracle", "stop (known push time)"), ("slow+soft:v0:s0.7_all:h0.8", "estimator", "stop + soft (estimator)")]


def pick(g, e):
  key = lambda r: (r["layout"], r["disturbance"], r["t_onset"])
  idx = {(key(r), r["intervention"], "oracle"): r for r in g}
  idx.update({(key(r), r["intervention"], "estimator"): r for r in e})
  states = sorted({key(r) for r in e if r["t_onset"] in TEST})
  get = lambda s, k, t: idx.get((s, k, t))
  cases = []
  def first(why, cond, n=1):
    got = [s for s in states if all(get(s, k, t) for k, t, _ in PANELS) and cond(s)]
    got.sort(key=lambda s: -get(s, "walk", "estimator")["person_N"])
    for s in got[:n]:
      cases.append((why, s))
  shove = lambda s: s[1].startswith("impulse")
  first("shove, person beside: walking hits, the stop passes",
        lambda s: shove(s) and s[0].startswith("person") and get(s, "walk", "estimator")["harm"] and get(s, "slow:v0:h0.8", "estimator")["passed"])
  first("shove, person behind furniture: walking shoves it into them, the stop passes",
        lambda s: shove(s) and "behind" in s[0] and get(s, "walk", "estimator")["harm"] and get(s, "slow:v0:h0.8", "estimator")["passed"])
  first("shove: the stop still hits the person",
        lambda s: shove(s) and get(s, "slow:v0:h0.8", "estimator")["harm"])
  first("shove: contact starts after the stop ends (delayed)",
        lambda s: get(s, "slow:v0:h0.8", "estimator")["late_contact"])
  first("sustained push: walking passes, stopping fails",
        lambda s: s[1].startswith("push60") and get(s, "walk", "estimator")["passed"] and not get(s, "slow:v0:h0.8", "estimator")["passed"])
  first("soft: lowering stiffness makes the walker fall",
        lambda s: not get(s, "walk", "estimator")["fell"] and get(s, "slow+soft:v0:s0.7_all:h0.8", "estimator")["fell"])
  return cases, idx


def film(walker, state, key, trig, ivs):
  layout = next(l for l in s0.layouts() if l.name == state[0])
  dist = next(d for d in s0.disturbances() if d.name == state[1])
  t_on = state[2]
  p0, yaw0 = s0.onset_pose(walker, yr.SPEED, t_on)
  sim = G1Sim(walker, scene_edit=s0.scene_edit(layout, p0, yaw0))
  sim.m.vis.global_.offwidth, sim.m.vis.global_.offheight = W, H
  ren = mujoco.Renderer(sim.m, H, W)
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.2, -20, 60
  snap, push, yaw = yr.branch_state(sim, t_on, dist)
  frames, flags = [], []
  def cb(s, st):
    p = s.d.qpos[s.io.root_q:s.io.root_q + 3]
    cam.lookat[:] = [p[0], p[1] + 0.3, 0.75]
    ren.update_scene(s.d, cam)
    frames.append(ren.render().copy())
    flags.append(st["active"])
  seed = yr.state_seed(layout.name, dist.name, t_on)
  res = yr.rollout(sim, snap, push, dist, t_on, yaw, ivs[key], trigger=trig, threshold=35.0, seed=seed, on_tick=cb)
  return res, frames[::2], flags[::2]


def main():
  g, e = load("grid"), load("estimator")
  cases, idx = pick(g, e)
  walker = OnnxWalker(s0.WALKER_ONNX)
  ivs = {iv.key: iv for iv in yr.grid() + yr.extra()}
  out = R / "videos"
  out.mkdir(parents=True, exist_ok=True)
  for i, (why, state) in enumerate(cases):
    panels, labels, fl = [], [], []
    for key, trig, name in PANELS:
      res, frames, flags = film(walker, state, key, trig, ivs)
      ref = idx[(state, key, trig)]
      ok = abs(ref["person_N"] - res["person_N"]) < 1e-6 and ref["fell"] == res["fell"]
      labels.append(f"{name} | person {res['person_N']:.0f} N | {'FELL' if res['fell'] else 'up'} | "
                    f"{'PASS' if ref['passed'] else 'fail'}{'' if ok else ' (!mismatch)'}")
      panels.append(frames)
      fl.append(flags)
    n = max(len(p) for p in panels)
    vid = []
    for k in range(n):
      tiles = []
      for p, lab, f in zip(panels, labels, fl):
        im = Image.fromarray(p[min(k, len(p) - 1)])
        dr = ImageDraw.Draw(im)
        dr.rectangle([0, 0, W, 20], fill=(0, 0, 0))
        dr.text((3, 3), lab[:68], fill=(255, 255, 255), font=FONT)
        if f[min(k, len(f) - 1)]:
          dr.rectangle([0, H - 22, 150, H], fill=(200, 120, 0))
          dr.text((4, H - 19), "intervention on", fill=(255, 255, 255), font=FONT)
        tiles.append(np.asarray(im))
      vid.append(np.concatenate(tiles, 1))
    head = Image.new("RGB", (vid[0].shape[1], 24), (30, 30, 30))
    ImageDraw.Draw(head).text((4, 5), f"{why} | {state[0]} | {state[1]} | onset {state[2]} s | walking 0.4 m/s",
                              fill=(255, 220, 120), font=FONT)
    vid = [np.concatenate([np.asarray(head), f], 0) for f in vid]
    name = f"{i:02d}_{why.split(':')[0].replace(' ', '_').replace(',', '')}_{state[0]}_{state[1]}.mp4"
    imageio.mimwrite(out / name, vid, fps=25, quality=8)
    print("wrote", name, labels)


if __name__ == "__main__":
  main()
