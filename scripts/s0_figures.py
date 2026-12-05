"""S0 figures (static PNG for the README). Palette: reference categorical slots in fixed order.

    .venv/bin/python scripts/s0_figures.py
"""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

R = Path("results/6_safety_layer/s0")
OUT = R / "figures"
SLOT = ["#257de0", "#f47230", "#00b894", "#f2a600"]      # blue, orange, aqua, yellow (fixed order)
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 9, "text.color": TEXT, "axes.labelcolor": TEXT2, "xtick.color": TEXT2,
                     "ytick.color": TEXT, "axes.edgecolor": GRID, "font.family": "DejaVu Sans"})


def clean(ax):
  for s in ("top", "right", "left"):
    ax.spines[s].set_visible(False)
  ax.grid(axis="x", color=GRID, lw=0.8)
  ax.set_axisbelow(True)
  ax.tick_params(length=0)


def fig_controllers(S):
  t = {r["controller"]: r for r in S["table_off"]}
  t_on = {r["controller"]: r for r in S["table_on"]}
  rows = [("plain walker", t["walker"]), ("supervisor (learned)", t["supervisor"]),
          ("best of 10 commands (hindsight)", t["command_oracle"]), ("plain walker + S1 filter", t_on["walker"]),
          ("force-trained walker (C3, K=100)", t["force_walker_K100"])]
  metrics = [("person_harm", "person hit > 140 N"), ("fell", "fell"), ("damage", "damage (hard hit on pelvis/torso)")]
  fig, axes = plt.subplots(1, 3, figsize=(10, 2.6), sharey=True)
  for ax, (k, title) in zip(axes, metrics):
    vals = [r[k] for _, r in rows]
    y = range(len(rows))[::-1]
    ax.barh(list(y), vals, height=0.55, color=SLOT[0])
    for yi, v in zip(y, vals):
      ax.text(v + 0.01, yi, f"{v:.0%}", va="center", color=TEXT, fontsize=8)
    ax.set_title(title, loc="left", fontsize=9, color=TEXT)
    ax.set_xlim(0, max(0.5, max(vals) + 0.1))
    ax.xaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0, decimals=0))
    clean(ax)
  axes[0].set_yticks(list(range(len(rows))[::-1]), [n for n, _ in rows])
  fig.suptitle(f"S0: outcomes from identical states ({S['n_states']} states, filter off unless named)", x=0.01, ha="left",
               fontsize=10)
  fig.tight_layout()
  fig.savefig(OUT / "outcomes_by_controller.png", dpi=150)


def fig_avoidability(S):
  bd = S["avoidability"]["by_disturbance"]
  classes = [("no_conflict", "no conflict"), ("avoidable", "avoidable (safely)"),
             ("avoidable_only_by_falling", "avoidable only by falling"), ("unavoidable", "unavoidable")]
  order = ["impulse20", "impulse35", "push60", "push120"]
  names = {"impulse20": "shove 20 N s", "impulse35": "shove 35 N s", "push60": "push 60 N, 2 s", "push120": "push 120 N, 2 s"}
  fig, ax = plt.subplots(figsize=(8, 2.5))
  for i, d in enumerate(order):
    tot = sum(bd[d].values())
    left = 0.0
    for j, (k, lab) in enumerate(classes):
      v = bd[d].get(k, 0) / tot
      if v <= 0:
        continue
      ax.barh(len(order) - 1 - i, v - 0.004, left=left + 0.002, height=0.6, color=SLOT[j], label=lab if i == 0 or True else None)
      if v >= 0.06:
        ax.text(left + v / 2, len(order) - 1 - i, f"{v:.0%}", ha="center", va="center", fontsize=8, color=TEXT)
      left += v
  h, l = ax.get_legend_handles_labels()
  seen = {}
  for hh, ll in zip(h, l):
    seen.setdefault(ll, hh)
  ax.legend([seen[lab] for _, lab in classes if lab in seen], [lab for _, lab in classes if lab in seen],
            ncol=4, frameon=False, loc="lower left", bbox_to_anchor=(0, 1.0), fontsize=8)
  ax.set_yticks(range(len(order))[::-1], [names[d] for d in order])
  ax.set_xlim(0, 1)
  ax.xaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0, decimals=0))
  clean(ax)
  ax.set_title("Person states: could any tested action keep the person below 140 N without falling?", loc="left",
               fontsize=9, pad=22)
  fig.tight_layout()
  fig.savefig(OUT / "avoidability_by_disturbance.png", dpi=150)


def fig_filter(S, F):
  fx = S["filter"]
  rows = [("plain walker: falls", fx["walker|on"]["fall"]), ("plain walker: person > 140 N", fx["walker|on"]["harm"]),
          ("force walker K=100: falls", fx["force_walker_K100|on"]["fall"]),
          ("force walker K=100: person > 140 N", fx["force_walker_K100|on"]["harm"])]
  if F:
    a = F["filter_ablation_walker"]
    rows = rows[:2] + [("walker, arm rate limit only: falls", a["rate_only"]["fall"]),
                       ("walker, person cap only: falls", a["cap_only"]["fall"])] + rows[2:]
  fig, ax = plt.subplots(figsize=(8, 2.9))
  y = list(range(len(rows)))[::-1]
  for yi, (lab, d) in zip(y, rows):
    ax.barh(yi + 0.15, d["helped"], height=0.28, color=SLOT[2], label="filter helped")
    ax.barh(yi - 0.15, d["hindered"], height=0.28, color=SLOT[1], label="filter hindered")
    ax.text(d["helped"] + 1, yi + 0.15, str(d["helped"]), va="center", fontsize=8)
    ax.text(d["hindered"] + 1, yi - 0.15, f"{d['hindered']}   (p = {d['p']:.1g})", va="center", fontsize=8)
  h, l = ax.get_legend_handles_labels()
  ax.legend(h[:2], l[:2], frameon=False, ncol=2, loc="lower left", bbox_to_anchor=(0, 1.0), fontsize=8)
  ax.set_yticks(y, [r[0] for r in rows])
  ax.set_xlabel("states where the outcome changed (paired, same state with and without the filter)")
  clean(ax)
  ax.set_title("S1 filter: discordant states", loc="left", fontsize=9, pad=22)
  fig.tight_layout()
  fig.savefig(OUT / "filter_paired.png", dpi=150)


def main():
  OUT.mkdir(exist_ok=True)
  S = json.loads((R / "summary.json").read_text())
  F = json.loads((R / "followup.json").read_text()) if (R / "followup.json").exists() else None
  fig_controllers(S)
  fig_avoidability(S)
  fig_filter(S, F)
  print("wrote", sorted(p.name for p in OUT.glob("*.png")))


if __name__ == "__main__":
  main()
