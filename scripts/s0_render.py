"""Film S0 cases: several controllers side by side from the identical branch state (cases.json from
s0_report.py). Each replay is checked against the benchmark row (the CPU simulation is deterministic).

    MUJOCO_GL=egl .venv/bin/python scripts/s0_render.py results/6_safety_layer/s0
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import imageio.v2 as imageio  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

try:
  FONT = ImageFont.load_default(size=13)
except TypeError:
  FONT = ImageFont.load_default()

from hsafe import s0  # noqa: E402
from hsafe.sim import G1Sim  # noqa: E402
from hsafe.supervisor import CMD_NAMES, DECISION_TICKS, Supervisor, candidates, features  # noqa: E402
from hsafe.walker import OnnxWalker  # noqa: E402

W, H = 480, 400


def replay(walker, sup, st: dict, controller: str, filt: str, renderer=None, cam=None):
  layout = next(l for l in s0.layouts() if l.name == st["layout"])
  dist = next(d for d in s0.disturbances() if d.name == st["disturbance"])
  speed, t_onset = st["speed"], st["t_onset"]
  p0, yaw0 = s0.onset_pose(walker, speed, t_onset)
  sim = G1Sim(walker, scene_edit=s0.scene_edit(layout, p0, yaw0))
  sim.reset()
  sim.command((speed, 0.0, 0.0))
  for _ in range(int(round((t_onset - s0.BRANCH_LEAD) / sim.ctrl_dt))):
    sim.step()
  sim.restore(sim.snapshot())          # exactly as the benchmark branches (mj_setState + mj_forward)
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
  tb = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "robot/torso_link")
  push = dist.make(t_onset, yaw, tuple(sim.m.body_ipos[tb]))
  lead = int(round(s0.BRANCH_LEAD / sim.ctrl_dt))
  total = lead + int(round(s0.HORIZON / sim.ctrl_dt))
  person_xy = None
  if layout.person:
    mid = sim.m.body_mocapid[mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_BODY, "person")]
    person_xy = tuple(sim.d.mocap_pos[mid, :2])
  fw = None
  if controller.startswith("force_walker"):
    K = float(controller.split("_K")[1].split("_")[0])
    fw = s0.ForceWalker(sim)
    fw.filter = s0.S1Filter(sim) if filt == "on" else None
    fw.full_gain = controller.endswith("fullgain")
    fw.start(K, v_task=speed, person_on=layout.person is not None)
  else:
    sim.action_filter = (s0.S1Filter(sim) if filt == "on" else s0.S1Filter(sim, observe_raw=False)
                         if filt == "on_applied_obs" else None)
  sim.pushes.append(push)
  mon = s0.Monitor(sim, t_onset, dist, speed)
  cmd_name = None if controller in ("walker", "supervisor") or fw else controller.split("+")[1]
  frames, choice = [], None
  fell_at = None
  for k in range(total):
    if k == lead + DECISION_TICKS and fw is None:
      f, side = features(sim, speed, person_xy)
      if controller == "supervisor":
        choice = sup.choose(f)
        cmd_name = None if choice == "nominal" else choice
      if cmd_name is not None:
        cmd = candidates(speed, side)[cmd_name]
        if len(cmd) == 2:
          sim.command(cmd[0])
          sim.exec.hands = np.asarray(cmd[1], float)
        else:
          sim.command(cmd)
    stop = mon.tick(sim.step())
    if renderer is not None:
      p = sim.d.qpos[sim.io.root_q:sim.io.root_q + 3]
      cam.lookat[:] = [p[0], p[1] + 0.3, 0.75]
      renderer.update_scene(sim.d, cam)
      frames.append(renderer.render().copy())
    if stop:
      fell_at = len(frames)
      break
  # hold the last frame so all panels have equal length
  if renderer is not None:
    while len(frames) < total:
      frames.append(frames[-1])
  return mon.result(), frames, choice


def main() -> None:
  d = Path(sys.argv[1] if len(sys.argv) > 1 else "results/6_safety_layer/s0")
  cases = json.loads((d / "cases.json").read_text())
  rows = {}
  for f in sorted(d.glob("rows_*.jsonl")):
    for l in f.read_text().splitlines():
      r = json.loads(l)
      rows[(r["layout"], r["disturbance"], r["speed"], r["t_onset"], r["controller"], r["filter"])] = r
  walker = OnnxWalker(s0.WALKER_ONNX)
  sup = Supervisor.load(s0.SUP_MODEL)
  out = d / "videos"
  out.mkdir(exist_ok=True)
  for i, c in enumerate(cases):
    st = c["state"]
    panels, labels = [], []
    for ctrl, filt in c["controllers"]:
      res, frames, choice = replay_render(walker, sup, st, ctrl, filt)
      ref = rows.get((st["layout"], st["disturbance"], st["speed"], st["t_onset"], ctrl, filt))
      match = ref is not None and abs(ref["person_N"] - res["person_N"]) < 1e-6 and ref["fell"] == res["fell"]
      lab = (f"{ctrl}{'+S1' if filt == 'on' else ' S1(naive)' if filt == 'on_applied_obs' else ''}"
             f"{' -> ' + choice if choice else ''} | person {res['person_N']:.0f} N | "
             f"{'FELL' if res['fell'] else 'up'}{' DAMAGE' if res['damage'] else ''}{'' if match else ' (!replay mismatch)'}")
      labels.append(lab)
      panels.append(frames)
    n = max(len(p) for p in panels)
    vid = []
    for k in range(n):
      tiles = []
      for p, lab in zip(panels, labels):
        im = Image.fromarray(p[min(k, len(p) - 1)])
        dr = ImageDraw.Draw(im)
        dr.rectangle([0, 0, W, 20], fill=(0, 0, 0))
        dr.text((3, 3), lab[:70], fill=(255, 255, 255), font=FONT)
        tiles.append(np.asarray(im))
      vid.append(np.concatenate(tiles, 1))
    head = Image.new("RGB", (vid[0].shape[1], 24), (30, 30, 30))
    ImageDraw.Draw(head).text((4, 5), f"{c['why']} | {st['layout']} | {st['disturbance']} | v={st['speed']} t0={st['t_onset']}",
                              fill=(255, 220, 120), font=FONT)
    head = np.asarray(head)
    vid = [np.concatenate([head, f], 0) for f in vid]
    name = f"{i:02d}_{c['why'].split(':')[0].split(',')[0].replace(' ', '_')}_{st['layout']}_{st['disturbance']}_v{st['speed']}.mp4"
    imageio.mimwrite(out / name, vid, fps=25, quality=8)
    print("wrote", out / name, labels)


def replay_render(walker, sup, st, ctrl, filt):
  layout = next(l for l in s0.layouts() if l.name == st["layout"])
  p0, yaw0 = s0.onset_pose(walker, st["speed"], st["t_onset"])
  probe = G1Sim(walker, scene_edit=s0.scene_edit(layout, p0, yaw0))
  probe.m.vis.global_.offwidth, probe.m.vis.global_.offheight = W, H
  renderer = mujoco.Renderer(probe.m, H, W)
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.0, -20, 60      # behind-right of the robot, looking toward the person on its left

  class R:
    """Renderer bound to whatever sim replay() builds (same model structure)."""
    def update_scene(self, data, camera):
      renderer.update_scene(data, camera)

    def render(self):
      return renderer.render()
  res, frames, choice = replay(walker, sup, st, ctrl, filt, renderer=R(), cam=cam)
  return res, frames[::2], choice      # 25 fps


if __name__ == "__main__":
  main()
