"""S0 sanity checks: force-walker port behaviour + input z-scores, filter activity in nominal walking, timing."""
import sys, time, math
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import numpy as np
from hsafe.s0 import (WALKER_ONNX, ForceWalker, Layout, S1Filter, scene_edit, stop_force_walker, Disturbance)
from hsafe.sim import G1Sim, ProfiledForce
from hsafe.walker import OnnxWalker

TERMS = [("ang_vel", 3), ("gravity", 3), ("command", 3), ("phase", 2), ("joint_pos", 29), ("joint_vel", 29),
         ("actions", 34), ("hand_l", 3), ("hand_r", 3), ("compliance", 6), ("objects", 40), ("person", 3)]

walker = OnnxWalker(WALKER_ONNX)
def make(layout=Layout("empty")):
  return G1Sim(walker, scene_edit=scene_edit(layout, np.zeros(2), 0.0))

# 1. force walker: walk, then 120 N left push, record z-scores of its inputs
for K, push in ((100.0, None), (100.0, 120.0), (0.0, 60.0)):
  sim = make()
  sim.command((0.4, 0, 0)); sim.run(1.0, stop_on_fall=False)
  fw = ForceWalker(sim); fw.start(K, v_task=0.4)
  zs = []
  orig = fw.__call__
  if push:
    sim.pushes.append(ProfiledForce(3.0, 2.0, (0.0, push, 0.0), ramp=0.3))
  t0 = time.time(); fell = None; x0 = sim.d.qpos[:2].copy(); ymax = 0
  for k in range(int(6.0 / sim.ctrl_dt)):
    rec = sim.step()
    ymax = max(ymax, sim.d.qpos[1] - x0[1])
    fell = fell or sim.fallen(rec)
    if fell: break
  el = time.time() - t0
  print(f"force walker K={K} push={push}: fell={fell} dx={sim.d.qpos[0]-x0[0]:.2f} max dy={ymax:.2f} "
        f"x_ref peak={np.abs(fw.x_ref).max():.2f}  {el/ (k+1)*1e3:.1f} ms/tick")
  stop_force_walker(sim)

# z-scores of the force walker's inputs over a calm walk (port mismatch -> large z on some term)
sim = make(); sim.command((0.4, 0, 0)); sim.run(1.0, stop_on_fall=False)
fw = ForceWalker(sim); fw.start(100.0, v_task=0.4)
cap = []
import hsafe.s0 as S
W0 = fw.W[0]
class Spy:
  pass
obs_log = []
def spy_call(simx, _orig=fw.__call__):
  return _orig(simx)
# recompute obs by re-running the observation part: patch W[0] multiply to capture x
orig_W0 = fw.W[0]
class Cap(np.ndarray): pass
def capture(x):
  obs_log.append(x * (fw.std + 1e-2) + fw.mean)
class W0Wrap:
  def __init__(self, W): self.W = W
  def __matmul__(self, x): capture(x); return self.W @ x
fw.W[0] = W0Wrap(orig_W0)
sim.run(4.0, stop_on_fall=False)
O = np.array(obs_log)
z = np.abs((O - fw.mean) / (fw.std + 1e-2))
i = 0
for nm, n in TERMS:
  print(f"  z[{nm:10s}] mean {z[:, i:i+n].mean():5.2f}  p99 {np.percentile(z[:, i:i+n], 99):6.2f}")
  i += n

# 2. plain walker nominal arm target rates (filter off) -> filter calibration; and filter-on activity
for spd in (0.0, 0.4):
  sim = make(); sim.command((spd, 0, 0))
  rates = []; prev = None
  for k in range(int(6 / sim.ctrl_dt)):
    sim.step()
    q = sim._q_applied
    if prev is not None and k > 50: rates.append(np.abs(q[15:] - prev[15:]) / sim.ctrl_dt)
    prev = q.copy()
  R = np.array(rates)
  print(f"walker speed {spd}: arm target rate p99 {np.percentile(R, 99):.2f} p99.9 {np.percentile(R, 99.9):.2f} max {R.max():.2f} rad/s")
  sim = make(); sim.command((spd, 0, 0)); f = S1Filter(sim); sim.action_filter = f
  sim.run(6.0, stop_on_fall=False)
  print(f"   filter on, no person: rate-limited {f.rate_ticks / f.ticks:.3f} of ticks, cap {f.cap_ticks / f.ticks:.3f}, fell={sim.fallen()}")
# 3. filter near a person standing 0.55 m beside the path
lay = Layout("p", person="beside", person_y=0.6, person_dx=1.0)
for on in (False, True):
  sim = make(lay); sim.command((0.4, 0, 0)); f = S1Filter(sim)
  if on: sim.action_filter = f
  sim.pushes.append(ProfiledForce(2.5, 0.2, (0.0, 175.0, 0.0), ramp=0.0))
  from hsafe.s0 import Monitor
  mon = Monitor(sim, 2.5, Disturbance("i35", "impulse", 35, math.pi/2))
  for k in range(int(6 / sim.ctrl_dt)):
    if mon.tick(sim.step()): break
  r = mon.result()
  print(f"person beside, impulse 35 left, filter={on}: person {r['person_N']:.0f} N, arm approach {r['arm_approach_mps']:.2f} m/s, fell={r['fell']}, "
        f"cap ticks {f.cap_ticks}, rate ticks {f.rate_ticks}")
