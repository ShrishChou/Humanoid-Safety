"""Yield-and-resume figure: shoves vs sustained pushes, four branches, held-out states, estimator trigger
(stop also with the known push time).  .venv/bin/python scripts/yr_figures.py"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from yr_report import TEST, load  # noqa: E402

SLOT = ["#257de0", "#f47230", "#00b894", "#f2a600"]
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 9, "text.color": TEXT, "axes.labelcolor": TEXT2, "xtick.color": TEXT,
                     "ytick.color": TEXT2, "axes.edgecolor": GRID})
g, e = load("grid"), load("estimator")
SERIES = [("ordinary walking", e, "walk"), ("stop, known push time", g, "slow:v0:h0.8"),
          ("stop, force estimator", e, "slow:v0:h0.8"), ("stop + soft, force estimator", e, "slow+soft:v0:s0.7_all:h0.8")]
METRICS = [("passed", "passed\n(all three)"), ("harm", "person\n> 140 N"), ("fell", "fell"), ("resumed", "resumed\nwalking")]
fig, axes = plt.subplots(1, 2, figsize=(11, 3.4), sharey=True)
for ax, (title, pre) in zip(axes, (("Shoves (20 / 35 N s)", "impulse"), ("Sustained pushes (60 / 120 N, 2 s)", "push"))):
  x = np.arange(len(METRICS))
  wbar = 0.19
  for j, (name, rows, key) in enumerate(SERIES):
    v = [r for r in rows if r["intervention"] == key and r["t_onset"] in TEST and r["disturbance"].startswith(pre)]
    vals = []
    for m, _ in METRICS:
      vv = [r for r in v if r["person"] != "none"] if m == "harm" else v
      vals.append(float(np.mean([r[m] for r in vv])))
    bars = ax.bar(x + (j - 1.5) * wbar, vals, width=wbar - 0.02, color=SLOT[j], label=name)
    for xi, val in zip(x + (j - 1.5) * wbar, vals):
      ax.text(xi, val + 0.015, f"{100 * val:.0f}", ha="center", fontsize=6.5, color=TEXT)
  ax.set_xticks(x, [lab for _, lab in METRICS])
  ax.set_ylim(0, 1.08)
  ax.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0, decimals=0))
  for s in ("top", "right", "left"):
    ax.spines[s].set_visible(False)
  ax.grid(axis="y", color=GRID, lw=0.8)
  ax.set_axisbelow(True)
  ax.tick_params(length=0)
  ax.set_title(title, loc="left", fontsize=9)
h, l = axes[0].get_legend_handles_labels()
fig.suptitle("Yield and resume, walking at 0.4 m/s: 256 held-out states (128 shoves, 128 pushes); bar labels in %",
             x=0.01, ha="left", y=0.98, fontsize=10)
fig.legend(h, l, frameon=False, ncol=4, loc="upper left", bbox_to_anchor=(0.01, 0.91), fontsize=8)
fig.tight_layout(rect=(0, 0, 1, 0.84))
out = Path("results/6_safety_layer/yield_resume/figures")
out.mkdir(parents=True, exist_ok=True)
fig.savefig(out / "shoves_vs_pushes.png", dpi=150)
print("wrote", out / "shoves_vs_pushes.png")
