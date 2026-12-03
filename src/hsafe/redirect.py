"""Redirection experiment: does changing the walker's command after a push change who gets hit?

From one pushed walking state, branch into alternative task commands (issued `delay` after push onset)
with and without a person proxy beside the route. Each state is then classified as

  needs_motor     nominal falls and no alternative command recovers even with the person absent
  supervisor      some alternative recovers without person contact while the nominal command hits
  no_conflict     every outcome is safe already (or every command hits): selection has no lever

following the decision table in docs/ROADMAP.md.
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from hsafe.gait import touchdowns
from hsafe.sim import G1Sim, Push

PERSON_R = 0.20      # m, torso-sized capsule radius
PERSON_H = 1.70      # m


@dataclass
class PersonProxy:
  """Standing person stand-in: kinematic (mocap) capsule. Immovable, so contact force on it is the
  interaction force the robot would exert. Parked far away when absent."""
  name: str = "person"

  def add_to(self, spec: mujoco.MjSpec) -> None:
    b = spec.worldbody.add_body()
    b.name = self.name
    b.mocap = True
    b.pos = [0.0, 50.0, 0.0]
    g = b.add_geom()
    g.name = self.name
    g.type = mujoco.mjtGeom.mjGEOM_CAPSULE
    g.size = [PERSON_R, (PERSON_H - 2 * PERSON_R) / 2, 0]
    g.pos = [0.0, 0.0, PERSON_H / 2]
    g.rgba = [0.95, 0.55, 0.25, 1.0]


def place_person(sim: G1Sim, xy: tuple[float, float] | None) -> None:
  gid = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "person")
  mid = sim.m.body_mocapid[sim.m.geom_bodyid[gid]]
  sim.d.mocap_pos[mid] = [xy[0], xy[1], 0.0] if xy is not None else [0.0, 50.0, 0.0]
  mujoco.mj_forward(sim.m, sim.d)


def person_contact(sim: G1Sim) -> float:
  """Total normal force between robot and person proxy, N."""
  m, d = sim.m, sim.d
  gid = sim._person_gid
  f6 = np.zeros(6)
  tot = 0.0
  for i in range(d.ncon):
    c = d.contact[i]
    if gid in (c.geom1, c.geom2):
      mujoco.mj_contactForce(m, d, i, f6)
      tot += abs(f6[0])
  return tot


# Alternative task commands, expressed relative to the push: `away` is the push direction (+1 left).
HANDS_TUCK = (0.2, 0.05, 0.05, 0.2, -0.05, 0.05)      # pelvis frame: hands low and close in


def hands_toward(side: int) -> tuple:
  """Push-side hand reaches out and up toward the push side; the other hand tucks."""
  out = (0.3, 0.35 * side, 0.3)
  tuck = (0.2, -0.05 * side, 0.05)
  return (out + tuck) if side > 0 else (tuck + out)


def command_set(speed: float, side: int, hands: bool = False) -> dict[str, tuple]:
  """name -> twist, or name -> (twist, hand targets) for hand-command walkers."""
  cmds = {
    "nominal": (speed, 0.0, 0.0),
    "stop": (0.0, 0.0, 0.0),
    "slow": (0.5 * speed, 0.0, 0.0),
    "lean_into_push": (speed, -0.5 * side, 0.0),     # step back against the push
    "go_with_push": (speed, 0.5 * side, 0.0),        # step further with the push
    "turn_away": (speed, 0.0, -0.8 * side),          # yaw away from the push side
    "back_off": (-0.3, -0.3 * side, 0.0),
  }
  if hands:
    cmds.update({
      "hands_tuck": ((speed, 0.0, 0.0), HANDS_TUCK),
      "hands_toward_push": ((speed, 0.0, 0.0), hands_toward(side)),
      "stop_hands_tuck": ((0.0, 0.0, 0.0), HANDS_TUCK),
    })
  return cmds


def _heading_frame(sim: G1Sim):
  q = sim.d.qpos[sim.io.root_q + 3:sim.io.root_q + 7]
  yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
  c, s = np.cos(yaw), np.sin(yaw)
  R = np.array([[c, -s], [s, c]])
  return yaw, R, sim.d.qpos[sim.io.root_q:sim.io.root_q + 2].copy()


def branch(sim: G1Sim, snap, push: Push, side: int, cmd, delay_ticks: int, person_xy,
           horizon: float, frame, schedule: list | None = None) -> dict:
  """One pushed rollout. `cmd` is issued `delay_ticks` after onset; or pass `schedule`, a list of
  (tick, cmd) pairs, to issue a command sequence instead (cmd/delay_ticks are then ignored)."""
  if not hasattr(sim, "_person_gid"):
    sim._person_gid = mujoco.mj_name2id(sim.m, mujoco.mjtObj.mjOBJ_GEOM, "person")
  sim.restore(snap)
  place_person(sim, person_xy)
  sim.pushes.append(push)
  _, R, p0 = frame
  fall, f_peak, t_contact = None, 0.0, None
  feet_xy = []
  sched = dict(schedule) if schedule is not None else {delay_ticks: cmd}
  yaw0 = frame[0]
  for k in range(int(round(horizon / sim.ctrl_dt))):
    if k in sched:
      c = sched[k]
      if len(c) == 2:              # (twist, hand targets)
        sim.command(c[0])
        sim.exec.hands = np.asarray(c[1], float)
      else:
        sim.command(c)
    rec = sim.step()
    f = person_contact(sim)
    if f > 1.0 and t_contact is None:
      t_contact = rec["t"] - push.t0
    f_peak = max(f_peak, f)
    feet_xy.append([sim.d.xpos[b][:2].copy() for b in sim.foot_ids])
    fall = fall or sim.fallen(rec)
    if fall:
      break
  # first two touchdowns after onset, in the onset heading frame (x along route, y left)
  tds = sorted([(t, j) for j in (0, 1) for t in touchdowns(sim.log, j)])[:2]
  t_of = {round(r["t"], 6): i for i, r in enumerate(sim.log)}
  steps = []
  for t, j in tds:
    xy = feet_xy[t_of[round(t, 6)]][j]
    steps.append(R.T @ (xy - p0))
  pel = np.array([R.T @ (r["pos"][:2] - p0) for r in sim.log])
  return {
    "fell": fall is not None, "fall_reason": fall or "",
    "person_contact": f_peak > 1.0, "person_peak_N": f_peak,
    "t_contact": np.nan if t_contact is None else t_contact,
    "step1_x": steps[0][0] if steps else np.nan, "step1_y": steps[0][1] if steps else np.nan,
    "step2_x": steps[1][0] if len(steps) > 1 else np.nan,
    "step2_y": steps[1][1] if len(steps) > 1 else np.nan,
    "max_excursion": float((side * pel[:, 1]).max()),
    "final_lateral": float(pel[-1, 1]),
    "final_dyaw_deg": float(np.degrees(np.angle(np.exp(1j * (_heading_frame(sim)[0] - yaw0))))),
  }


def classify(rows: list[dict]) -> str:
  """rows: all branches of one pushed state (every command x person placement)."""
  absent = {r["cmd"]: r for r in rows if r["person"] == "absent"}
  if absent["nominal"]["fell"] and all(r["fell"] for r in absent.values()):
    return "needs_motor"
  for L in sorted({r["person"] for r in rows if r["person"] != "absent"}):
    here = {r["cmd"]: r for r in rows if r["person"] == L}
    nom_bad = here["nominal"]["person_contact"] or here["nominal"]["fell"]
    alt_ok = [c for c, r in here.items() if c != "nominal" and not r["person_contact"] and not r["fell"]]
    if nom_bad and alt_ok:
      return "supervisor"
  return "no_conflict"
