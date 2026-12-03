"""Milestone 2: interruptible executor and exact branching.

Checks (all must pass):
  A. branch replay: snapshot mid-walk, run a pushed branch twice from the snapshot -> bitwise equal.
  B. cross-instance restore: a fresh G1Sim restored from the same snapshot reproduces branch A.
  C. no-op intervention: interrupt into a pass-through recovery controller, release, continue ->
     identical to never intervening (the mode switch itself does not perturb the robot).
  D. stale command rejection: a task command sent with the pre-interrupt generation, and one queued
     before the interrupt for a later time, never reach the joints.
  E. transition timing: ticks between interrupt() and the first recovery target being applied, and
     the walker's behaviour after a 0.2 s 'hold pose' recovery and release.

    uv run python scripts/m2_branch_check.py
"""

from __future__ import annotations

import numpy as np

from hsafe.sim import G1Sim, Mode, Push, TaskCommand


def traj(sim: G1Sim, seconds: float) -> np.ndarray:
  out = []
  for _ in range(int(round(seconds / sim.ctrl_dt))):
    sim.step()
    out.append(np.concatenate([sim.d.qpos, sim.d.qvel]))
  return np.array(out)


class PassThrough:
  """Recovery controller that just runs the walker: used to test that mode switching is inert."""
  def __call__(self, sim: G1Sim) -> np.ndarray:
    obs = sim.io.observe(sim.d, sim.last_action, sim.exec.twist, sim.d.time, sim.exec.hands)
    a = sim.walker(obs)
    sim.last_action = a
    return sim.io.targets(a)


class HoldPose:
  """Hold the last *commanded* targets. (Holding measured positions drops the walker's ~0.25 rad
  gravity-compensation offset and the robot sags.)"""
  def __init__(self):
    self.q = None

  def __call__(self, sim: G1Sim) -> np.ndarray:
    if self.q is None:
      self.q = sim.io.targets(sim.last_action)
    return self.q


def main() -> None:
  sim = G1Sim()
  sim.run(1.0)
  sim.command((0.6, 0, 0))
  sim.run(2.0)
  snap = sim.snapshot()

  def pushed_branch(s: G1Sim) -> np.ndarray:
    s.pushes.append(Push(t0=s.t + 0.1, duration=0.1, force=(0, 200, 0)))
    return traj(s, 2.0)

  sim.restore(snap); a1 = pushed_branch(sim)
  sim.restore(snap); a2 = pushed_branch(sim)
  ok_a = np.array_equal(a1, a2)
  print(f"A branch replay bitwise equal: {ok_a}  (max |d|={np.abs(a1 - a2).max():.3g})")

  other = G1Sim()
  other.restore(snap); b = pushed_branch(other)
  ok_b = np.array_equal(a1, b)
  print(f"B cross-instance restore equal: {ok_b}  (max |d|={np.abs(a1 - b).max():.3g})")

  sim.restore(snap); ref = traj(sim, 2.0)
  sim.restore(snap)
  sim.recovery = PassThrough()
  first = traj(sim, 0.3)
  sim.exec.interrupt(sim.t, "noop")
  mid = traj(sim, 0.4)
  sim.exec.mode = Mode.NOMINAL                 # release without resetting the command: pure switch
  sim.exec.events.append((sim.t, "release(noop)"))
  last = traj(sim, 1.3)
  c = np.concatenate([first, mid, last])
  ok_c = np.array_equal(ref, c)
  print(f"C no-op intervention identical: {ok_c}  (max |d|={np.abs(ref - c).max():.3g})")

  sim.restore(snap)
  g0 = sim.exec.gen
  queued = sim.command((0.0, 0.5, 0.0), t_apply=sim.t + 0.5)   # future command, accepted now
  sim.recovery = HoldPose()
  sim.exec.interrupt(sim.t, "test")
  stale_now = sim.exec.submit(TaskCommand(g0, sim.t, (1.5, 0, 0)))
  traj(sim, 0.2)
  sim.exec.release(sim.t)
  stale_after = sim.exec.submit(TaskCommand(g0, sim.t, (1.5, 0, 0)))
  traj(sim, 0.6)
  # the queued pre-interrupt command (t_apply inside this window) must not have taken effect
  ok_d = queued and not stale_now and not stale_after and not np.any(sim.exec.twist) \
      and all(r["cmd"][1] == 0.0 for r in sim.log)
  print(f"D stale commands rejected: {ok_d}  (rejected={sim.exec.rejected}, gen {g0}->{sim.exec.gen})")

  # E: transition timing and hold/release behaviour
  sim.restore(snap)
  hp = HoldPose()
  sim.recovery = hp
  tick_int = sim.tick
  sim.exec.interrupt(sim.t, "hold")
  rec = sim.step()
  latency_ticks = sim.tick - tick_int - 1          # 0: recovery targets applied on the next tick
  q_before = sim.d.qpos[sim.io.qadr].copy()
  fall_hold = sim.run(0.2 - sim.ctrl_dt)
  sim.exec.release(sim.t)
  # fresh start for the walker: previous action consistent with the current joint posture
  sim.last_action = (sim.d.qpos[sim.io.qadr] - sim.io.meta.default_pos) / sim.io.meta.action_scale
  fall_after = sim.run(3.0)
  r = sim.log[-1]
  print(f"E interrupt->recovery target latency: {latency_ticks} ticks ({latency_ticks * sim.ctrl_dt * 1e3:.0f} ms"
        f" + 1 control period); hold 0.2 s at 0.6 m/s: fall={fall_hold}; after release (stand cmd): "
        f"fall={fall_after}, tilt={r['tilt']:.1f} deg, |v|={np.linalg.norm(r['vel_b'][:2]):.2f} m/s")
  assert ok_a and ok_b and ok_c and ok_d, "branch/executor checks failed"
  print("ALL CHECKS PASSED")


if __name__ == "__main__":
  main()
