"""Film shadow-mode detection cases from the recorded streams: each frame is the recorded robot state
(kinematic replay of measured qpos, so the picture is exactly the episode that was scored), with a strip
underneath showing both detectors' scores against their frozen thresholds, the true applied force
(scoring only) and alert onsets.

Cases (picked from results/7_supervisor/shadow/summary.json thresholds):
  per controller: worst clean false alarm (most observer alerts), a detected shove, the
  least-detected sustained push; APEX clean falls; SuperMimic tracking failures on the Dex3 model;
  sensor faults that alert on a clean episode.

    MUJOCO_GL=egl .venv/bin/python scripts/shadow_render.py      (GPU node: slurm/shadow_render.sbatch)
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import imageio.v2 as imageio  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

import shadow_eval as se  # noqa: E402
from shadow_streams import make_sim  # noqa: E402

OUT = Path("results/7_supervisor/videos")
W, H, SH = 560, 420, 150
FONT = ImageFont.load_default(size=13)


def sigma():
  calib = [e for e in se.load_scores("dex3") if e["meta"]["kind"] == "clean" and e["meta"]["i"] % 4 == 0]
  return np.std(np.vstack([e["dv"][25:] for e in calib]), axis=0) + 1e-6


def score_file(ctrl, stem, fault="none"):
  z = np.load(se.ROOT / ctrl / f"scores_{fault}_{stem}.npz")
  return dict(t=z["t"], F=z["F"], t_ctrl=z["t_ctrl"], dv=z["dv"], meta=json.loads(str(z["meta"])))


def pick(thr, sig):
  cases = []
  for c in se.CONTROLLERS:
    eps = se.load_scores(c)
    clean = [e for e in eps if e["meta"]["kind"] == "clean" and se.nominal(c, e) and not (c == "dex3" and e["meta"]["i"] % 4 == 0)]
    n_fa = lambda e: len([x for x in se.events(e["t"], e["F"], thr["observer"]) if x > e["t"][0] + 1.0])
    worst = max(clean, key=n_fa, default=None)
    if worst is not None and n_fa(worst) > 0:
      ev = [x for x in se.events(worst["t"], worst["F"], thr["observer"]) if x > worst["t"][0] + 1.0]
      cases.append((c, worst["name"], "none", f"worst clean false alarm ({n_fa(worst)} observer alerts)", ev[0] - 3, ev[0] + 4))
    dist = [e for e in eps if e["meta"]["kind"] == "disturbed"]
    def lat(e):
      ev = se.events(e["t"], e["F"], thr["observer"])
      post = ev[ev >= e["meta"]["push_t0"]]
      return post[0] - e["meta"]["push_t0"] if len(post) else np.inf
    sh = [e for e in dist if e["meta"]["dist"] == "impulse35" and e["meta"]["dir"] == "left"]
    if sh:
      e = sh[0]
      cases.append((c, e["name"], "none", f"35 N s shove from the left (observer latency {1000 * lat(e):.0f} ms)",
                    e["meta"]["push_t0"] - 2, e["meta"]["push_t0"] + 4))
    pu = [e for e in dist if e["meta"]["dist"] == "push60"]
    if pu:
      e = max(pu, key=lat)
      cases.append((c, e["name"], "none", f"60 N push, slowest observer detection ({1000 * lat(e):.0f} ms)",
                    e["meta"]["push_t0"] - 2, e["meta"]["push_t0"] + 4))
    for e in [e for e in eps if e["meta"]["kind"] == "clean" and not se.nominal(c, e)][:2]:
      tf = se.fall_time(c, e["meta"])
      tf = tf if np.isfinite(tf) else e["t"][-1] - 2
      why = "SuperMimic tracking failure on the Dex3 model" if c == "supermimic" else "controller fell in clean operation"
      cases.append((c, e["name"], "none", f"{why}: {e['meta'].get('clip_name') or ''}", tf - 5, tf + 2))
    for fault in ("freeze", "bias"):
      fe = [e for e in se.load_scores(c, fault) if e["meta"]["kind"] == "clean" and se.nominal(c, e)]
      for e in fe:
        ev = se.events(e["t"], e["F"], thr["observer"])
        if np.any((ev >= 1.0) & (ev < 3.0)):
          cases.append((c, e["name"].replace(f"scores_{fault}_", "scores_none_"), fault,
                        f"sensor fault '{fault}' at 1-3 s, no disturbance: observer alerts", 0.0, 5.0))
          break
  return cases


def film(ctrl, name, fault, why, t0, t1, thr, sig):
  stem = name.replace("scores_none_", "").replace(".npz", "")
  z = np.load(se.ROOT / ctrl / f"{stem}.npz")
  s = score_file(ctrl, stem, fault)
  cv = se.cv_score(s, sig)
  t, qpos, Ft = z["t"], z["qpos"], np.linalg.norm(z["F_true"], axis=1)
  t0, t1 = max(t0, t[0]), min(t1, t[-1])
  sim = make_sim(ctrl)
  sim.m.vis.global_.offwidth, sim.m.vis.global_.offheight = W, H
  ren = mujoco.Renderer(sim.m, H, W)
  cam = mujoco.MjvCamera()
  cam.distance, cam.elevation, cam.azimuth = 3.0, -18, 70
  ev_o = se.events(s["t"], s["F"], thr["observer"])
  ev_c = se.events(s["t_ctrl"], cv, thr["cv"])
  frames = []
  for tk in np.arange(t0, t1, 0.04):
    k = int(np.searchsorted(t, tk))
    k = min(k, len(t) - 1)
    sim.d.qpos[:qpos.shape[1]] = qpos[k]
    mujoco.mj_forward(sim.m, sim.d)
    p = sim.d.qpos[:3]
    cam.lookat[:] = [p[0], p[1], 0.7]
    ren.update_scene(sim.d, cam)
    im = Image.fromarray(ren.render().copy())
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, W, 38], fill=(0, 0, 0))
    dr.text((4, 3), f"{ctrl} | {stem} | t = {tk:5.2f} s", fill=(255, 255, 255), font=FONT)
    dr.text((4, 20), why[:80], fill=(255, 220, 120), font=FONT)
    if np.any((ev_o <= tk) & (ev_o > tk - 0.5)) or np.any((ev_c <= tk) & (ev_c > tk - 0.5)):
      dr.rectangle([W - 90, H - 24, W, H], fill=(200, 40, 40))
      dr.text((W - 84, H - 20), "ALERT", fill=(255, 255, 255), font=FONT)
    strip = Image.new("RGB", (W, SH), (20, 20, 20))
    ds = ImageDraw.Draw(strip)
    X = lambda x: (x - t0) / (t1 - t0) * (W - 10) + 5
    Y = lambda v: SH - 18 - min(v, 3.0) / 3.0 * (SH - 30)
    ds.line([(5, Y(1.0)), (W - 5, Y(1.0))], fill=(120, 120, 120))
    for tt, v, col in ((t, Ft / 60.0, (90, 90, 200)), (s["t"], s["F"] / thr["observer"], (240, 160, 40)),
                       (s["t_ctrl"], cv / thr["cv"], (80, 200, 120))):
      m = (tt >= t0) & (tt <= tk)
      if m.sum() > 1:
        ds.line(list(zip(map(X, tt[m][::2]), map(Y, v[m][::2]))), fill=col, width=2)
    for evs, col in ((ev_o, (240, 160, 40)), (ev_c, (80, 200, 120))):
      for x in evs[(evs >= t0) & (evs <= tk)]:
        ds.line([(X(x), 8), (X(x), SH - 18)], fill=col)
    ds.line([(X(tk), 0), (X(tk), SH)], fill=(255, 255, 255))
    ds.text((5, SH - 15), f"orange: observer |F|/{thr['observer']} N   green: surprise/{thr['cv']}   blue: true force/60 N   "
            f"grey: threshold", fill=(200, 200, 200), font=FONT)
    frames.append(np.concatenate([np.asarray(im), np.asarray(strip)], 0))
  name = f"{ctrl}_{stem.split('_', 1)[1]}_{fault}.mp4"
  imageio.mimwrite(OUT / name, frames, fps=25, quality=8)
  return name


def main():
  OUT.mkdir(parents=True, exist_ok=True)
  summ = json.loads(Path("results/7_supervisor/shadow/summary.json").read_text())
  thr = summ["thresholds_fitted_on_dex3_calibration"]
  sig = sigma()
  cases = pick(thr, sig)
  index = []
  for c in cases:
    n = film(*c, thr, sig)
    index.append(dict(file=n, controller=c[0], episode=c[1], fault=c[2], why=c[3], window=[round(c[4], 2), round(c[5], 2)]))
    print("wrote", n, "|", c[3])
  (Path("results/7_supervisor") / "videos_index.json").write_text(json.dumps(index, indent=1))


if __name__ == "__main__":
  main()
