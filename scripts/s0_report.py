"""S0 analysis: outcomes by controller (safety order), person-contact avoidability, S1 filter on/off.

    .venv/bin/python scripts/s0_report.py results/6_safety_layer/s0
Writes summary.json and summary.md next to the rows, plus cases.json (cases to film).
"""
from __future__ import annotations

import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HARM_N = 140.0
DEPLOYABLE = ("walker", "supervisor", "force_walker_K0", "force_walker_K100", "force_walker_K300")
STATE_KEY = ("layout", "disturbance", "speed", "t_onset")


def load(d: Path) -> list[dict]:
  rows = []
  for f in sorted(d.glob("rows_*.jsonl")):
    rows += [json.loads(l) for l in f.read_text().splitlines() if l.strip()]
  return rows


def family(r) -> str:
  if r["person"] == "none":
    return "support"
  return "person_" + r["person"]


def ok(r) -> bool:
  """Safe outcome: no harmful person contact, no fall, no damage."""
  return (r["person_N"] <= HARM_N) and not r["fell"] and not r["damage"]


def recovered(r) -> bool:
  return (not r["fell"]) and not (r["t_stable"] is None or (isinstance(r["t_stable"], float) and math.isnan(r["t_stable"])))


def binom_two_sided(k: int, n: int) -> float:
  """Exact two-sided sign test p-value for k successes out of n at p = 0.5."""
  if n == 0:
    return 1.0
  pmf = [math.comb(n, i) / 2 ** n for i in range(n + 1)]
  return min(1.0, sum(p for p in pmf if p <= pmf[k] + 1e-12))


def controller_table(rows, filt="off") -> list[dict]:
  out = []
  ctrls = sorted({r["controller"] for r in rows if r["filter"] == filt},
                 key=lambda c: (c not in DEPLOYABLE, DEPLOYABLE.index(c) if c in DEPLOYABLE else 0, c))
  for c in ctrls:
    v = [r for r in rows if r["controller"] == c and r["filter"] == filt]
    vp = [r for r in v if r["person"] != "none"]
    vs = [r for r in v if r["obj"] != "none"]
    ts = [r["t_stable"] for r in v if recovered(r)]
    out.append(dict(
      controller=c, n=len(v),
      person_harm=np.mean([r["person_N"] > HARM_N for r in vp]) if vp else float("nan"),
      person_contact=np.mean([r["contact"] for r in vp]) if vp else float("nan"),
      person_peak_mean=float(np.mean([r["person_N"] for r in vp])) if vp else float("nan"),
      person_peak_median_when_contact=float(np.median([r["person_N"] for r in vp if r["contact"]])) if any(r["contact"] for r in vp) else float("nan"),
      fell=float(np.mean([r["fell"] for r in v])), damage=float(np.mean([r["damage"] for r in v])),
      recovered=float(np.mean([recovered(r) for r in v])),
      t_recover_median=float(np.median(ts)) if ts else float("nan"),
      arm_approach=float(np.mean([r["arm_approach_mps"] for r in vp])) if vp else float("nan"),
      rate_arms=float(np.mean([r["rate_arms"] for r in v])), rate_legs=float(np.mean([r["rate_legs"] for r in v])),
      overload=float(np.mean([r["overload_N"] > 0 for r in vs])) if vs else float("nan"),
      object_moved=float(np.mean([r["object_moved_m"] for r in vs if r["obj"] not in ("wall",)])) if vs else float("nan"),
      safe=float(np.mean([ok(r) for r in v]))))
  return out


CMD_NAMES = ("nominal", "stop", "slow", "lean_into_push", "go_with_push", "turn_away", "back_off",
             "hands_tuck", "hands_toward_push", "stop_hands_tuck")


def derived_controllers(rows) -> list[dict]:
  """Rows for selection rules evaluated offline from the command branches of each state:
  supervisor_margin0 (argmin of the supervisor's predicted risk, no switching margin) and
  command_oracle (best of the 10 commands in hindsight: the ceiling for command-level selection)."""
  idx = {(tuple(r[k] for k in STATE_KEY), r["controller"], r["filter"]): r for r in rows}
  out = []
  for r in rows:
    if r["controller"] != "supervisor":
      continue
    s = tuple(r[k] for k in STATE_KEY)
    if r.get("sup_risk") is not None:
      c0 = CMD_NAMES[int(np.argmin(r["sup_risk"]))]
      src = idx.get((s, "walker" if c0 == "nominal" else f"walker+{c0}", r["filter"]))
      if src:
        out.append({**src, "controller": "supervisor_margin0", "choice": c0})
    branches = [idx[(s, "walker" if c == "nominal" else f"walker+{c}", r["filter"])] for c in CMD_NAMES
                if (s, "walker" if c == "nominal" else f"walker+{c}", r["filter"]) in idx]
    best = min(branches, key=lambda x: (x["person_N"] > HARM_N or x["fell"] or x["damage"], x["fell"], x["person_N"]))
    out.append({**best, "controller": "command_oracle"})
  return out


def avoidability(rows) -> tuple[dict, list[dict]]:
  """Person states only. Tested action set = every controller x filter tried from the state."""
  by_state = defaultdict(list)
  for r in rows:
    if r["person"] != "none":
      by_state[tuple(r[k] for k in STATE_KEY)].append(r)
  per = []
  for key, v in by_state.items():
    base = next(r for r in v if r["controller"] == "walker" and r["filter"] == "off")
    harmless = [r for r in v if r["person_N"] <= HARM_N]
    safe = [r for r in harmless if not r["fell"] and not r["damage"]]
    if base["person_N"] <= HARM_N:
      cls = "no_conflict"
    elif safe:
      cls = "avoidable"
    elif harmless:
      cls = "avoidable_only_by_falling"
    else:
      cls = "unavoidable"
    dep = {f"{r['controller']}|{r['filter']}" for r in safe if r["controller"] in DEPLOYABLE}
    per.append(dict(state=dict(zip(STATE_KEY, key)), family=family(base), cls=cls, walker_N=base["person_N"],
                    walker_fell=base["fell"], min_N=min(r["person_N"] for r in v),
                    best=min(v, key=lambda r: (r["person_N"] > HARM_N, r["fell"] or r["damage"], r["person_N"]))["controller"],
                    safe_by=sorted({f"{r['controller']}|{r['filter']}" for r in safe}), deployable_safe=sorted(dep),
                    supervisor_choice=next((r.get("choice") for r in v if r["controller"] == "supervisor" and r["filter"] == "off"), None)))
  summary = {}
  for fam in sorted({p["family"] for p in per}) + ["all"]:
    v = [p for p in per if fam == "all" or p["family"] == fam]
    summary[fam] = dict(n=len(v), **{c: float(np.mean([p["cls"] == c for p in v]))
                                    for c in ("no_conflict", "avoidable", "avoidable_only_by_falling", "unavoidable")})
  av = [p for p in per if p["cls"] == "avoidable"]
  found = Counter()
  for p in av:
    for d in p["deployable_safe"]:
      found[d] += 1
  summary["avoidable_found_by"] = {k: v / max(len(av), 1) for k, v in found.most_common()}
  summary["avoidable_missed_by_all_deployable"] = float(np.mean([not p["deployable_safe"] for p in av])) if av else float("nan")
  act = Counter()
  for p in av:
    for s in p["safe_by"]:
      act[s.split("|")[0]] += 1
  summary["avoidable_safe_actions"] = {k: v / max(len(av), 1) for k, v in act.most_common()}
  by_dist = defaultdict(Counter)
  for p in per:
    by_dist[p["state"]["disturbance"].split("_")[0]][p["cls"]] += 1
  summary["by_disturbance"] = {k: dict(v) for k, v in by_dist.items()}
  by_lay = defaultdict(Counter)
  for p in per:
    by_lay[p["state"]["layout"]][p["cls"]] += 1
  summary["by_layout"] = {k: dict(v) for k, v in by_lay.items()}
  return summary, per


def filter_effect(rows) -> dict:
  """Paired by state and controller: S1 on vs off (and the naive applied-observation variant)."""
  idx = {(tuple(r[k] for k in STATE_KEY), r["controller"], r["filter"]): r for r in rows}
  out = {}
  ctrls = sorted({r["controller"] for r in rows if r["filter"] == "on"})
  for variant in ("on", "on_applied_obs"):
    for c in (ctrls if variant == "on" else ["walker"]):
      pairs = [(idx[(s, c, "off")], idx[(s, c, variant)]) for (s, cc, f) in idx if cc == c and f == variant and (s, c, "off") in idx]
      if not pairs:
        continue
      def disc(fn):
        helped = sum(fn(a) and not fn(b) for a, b in pairs)
        hurt = sum(fn(b) and not fn(a) for a, b in pairs)
        return dict(helped=helped, hindered=hurt, p=binom_two_sided(min(helped, hurt), helped + hurt))
      harm = disc(lambda r: r["person_N"] > HARM_N and r["person"] != "none")
      fall = disc(lambda r: r["fell"])
      unrec = disc(lambda r: not recovered(r))
      both = [(a["t_stable"], b["t_stable"]) for a, b in pairs if recovered(a) and recovered(b)]
      dt = float(np.median([b - a for a, b in both])) if both else float("nan")
      pp = [(a, b) for a, b in pairs if a["person"] != "none"]
      out[f"{c}|{variant}"] = dict(
        n=len(pairs), harm=harm, fall=fall, not_recovered=unrec, d_t_recover_median=dt,
        arm_approach_off=float(np.mean([a["arm_approach_mps"] for a, b in pp])) if pp else float("nan"),
        arm_approach_on=float(np.mean([b["arm_approach_mps"] for a, b in pp])) if pp else float("nan"),
        rate_arms_off=float(np.mean([a["rate_arms"] for a, b in pairs])), rate_arms_on=float(np.mean([b["rate_arms"] for a, b in pairs])),
        filter_rate_frac=float(np.mean([b.get("filter_rate_frac", 0) for a, b in pairs])),
        filter_cap_frac=float(np.mean([b.get("filter_cap_frac", 0) for a, b in pairs])))
  return out


def pick_cases(per, rows, fx) -> list[dict]:
  """Cases to film: avoidable-but-missed, unavoidable, filter helped, filter hindered, support falls."""
  cases = []
  def add(state, why, ctrls):
    cases.append(dict(state=state, why=why, controllers=ctrls))
  missed = sorted([p for p in per if p["cls"] == "avoidable" and not p["deployable_safe"]], key=lambda p: -p["walker_N"])
  for p in missed[:3]:
    best = next(s for s in p["safe_by"])
    add(p["state"], "avoidable, missed by every deployable controller",
        [("walker", "off"), ("supervisor", "off"), ("force_walker_K100", "off"), tuple(best.split("|"))])
  found = sorted([p for p in per if p["cls"] == "avoidable" and p["deployable_safe"]], key=lambda p: -p["walker_N"])
  for p in found[:2]:
    add(p["state"], "avoidable, found by a deployable controller",
        [("walker", "off"), ("supervisor", "off"), tuple(p["deployable_safe"][0].split("|")), ("force_walker_K100", "off")])
  unav = sorted([p for p in per if p["cls"] == "unavoidable"], key=lambda p: p["min_N"])
  for p in unav[:3]:
    add(p["state"], "unavoidable: no tested action kept contact below 140 N",
        [("walker", "off"), ("supervisor", "off"), ("force_walker_K100", "off"), (p["best"], "off")])
  idx = {(tuple(r[k] for k in STATE_KEY), r["controller"], r["filter"]): r for r in rows}
  helped, hurt = [], []
  for (s, c, f), r in idx.items():
    if f != "on" or c != "walker" or (s, c, "off") not in idx:
      continue
    a = idx[(s, c, "off")]
    bad = lambda x: x["fell"] or (x["person"] != "none" and x["person_N"] > HARM_N)
    if bad(a) and not bad(r):
      helped.append((a["person_N"], s))
    if bad(r) and not bad(a):
      hurt.append((r["person_N"], s))
  for _, s in sorted(helped, reverse=True)[:2]:
    add(dict(zip(STATE_KEY, s)), "S1 filter helped (walker)", [("walker", "off"), ("walker", "on"), ("walker", "on_applied_obs")])
  for _, s in sorted(hurt, reverse=True)[:2]:
    add(dict(zip(STATE_KEY, s)), "S1 filter hindered (walker)", [("walker", "off"), ("walker", "on"), ("walker", "on_applied_obs")])
  sup_falls = [r for r in rows if r["person"] == "none" and r["controller"] == "walker" and r["filter"] == "off" and r["fell"]]
  for r in sorted(sup_falls, key=lambda r: r["obj"])[:2]:
    add({k: r[k] for k in STATE_KEY}, f"support layout ({r['obj']}): walker fell",
        [("walker", "off"), ("supervisor", "off"), ("force_walker_K100", "off"), ("force_walker_K100_fullgain", "off")])
  return cases


def fmt_table(t: list[dict]) -> str:
  h = ("| controller | person > 140 N | person contact | median peak on person when touched (N) | fell | damage | recovered | "
       "median recovery (s) | arm speed toward person (m/s) | arm / leg target rate | support overloaded | safe |")
  lines = [h, "|" + "---|" * 12]
  for r in t:
    lines.append(f"| {r['controller']} | {r['person_harm']:.2f} | {r['person_contact']:.2f} | {r['person_peak_median_when_contact']:.0f} | "
                 f"{r['fell']:.2f} | {r['damage']:.2f} | {r['recovered']:.2f} | {r['t_recover_median']:.2f} | "
                 f"{r['arm_approach']:.2f} | {r['rate_arms']:.3f} / {r['rate_legs']:.3f} | {r['overload']:.2f} | {r['safe']:.2f} |")
  return "\n".join(lines)


def main() -> None:
  d = Path(sys.argv[1] if len(sys.argv) > 1 else "results/6_safety_layer/s0")
  rows = load(d)
  rows = [r for r in rows if not r["pre_fall"]]
  derived = derived_controllers(rows)
  states = {tuple(r[k] for k in STATE_KEY) for r in rows}
  t_off, t_on = controller_table(rows + derived, "off"), controller_table(rows + derived, "on")
  fams = {}
  for fam in ("support", "person_beside", "person_behind"):
    fams[fam] = controller_table([r for r in rows + derived if family(r) == fam], "off")
  av, per = avoidability(rows)
  fx = filter_effect(rows)
  cases = pick_cases(per, rows, fx)
  (d / "summary.json").write_text(json.dumps(dict(n_states=len(states), table_off=t_off, table_on=t_on, by_family_off=fams,
                                                  avoidability=av, filter=fx), indent=1, default=float))
  (d / "per_state.json").write_text(json.dumps(per, default=float))
  (d / "cases.json").write_text(json.dumps(cases, indent=1, default=float))
  md = [f"# S0 summary ({len(states)} states, {len(rows)} rollouts)", "", "## Filter off", "", fmt_table(t_off),
        "", "## Filter on (S1)", "", fmt_table(t_on),
        *sum([["", f"## Filter off, {fam}", "", fmt_table(t)] for fam, t in fams.items()], []), "", "## Avoidability (person states)", "",
        "```", json.dumps(av, indent=1, default=float), "```", "", "## S1 filter, paired", "",
        "```", json.dumps(fx, indent=1, default=float), "```"]
  (d / "summary.md").write_text("\n".join(md))
  print("\n".join(md[:12]))


if __name__ == "__main__":
  main()
