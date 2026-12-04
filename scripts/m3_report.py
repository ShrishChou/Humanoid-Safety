"""Merge milestone-3 shards, write severity bands, figures, and matched video cases.

Severity band of a (speed, point, direction, impulse) cell, over its 12 gait-phase onsets:
  easy        nominal walker never falls
  recoverable nominal falls at some onsets but not others -> a supervisor has room to help
  severe      nominal falls at every onset -> needs a different action (hand support / descent)

    uv run python scripts/m3_report.py --res results/1_walker_baselines/sumo/push_map
"""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
SERIES = ["#257de0", "#f47230", "#00b894"]
SEQ = LinearSegmentedColormap.from_list("seq", ["#ffffff", "#cce3fd", "#84b9f3", "#338ced",
                                                "#1b64be", "#0e3d7e"])
plt.rcParams.update({"font.size": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2, "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False})


def load(res: Path) -> list[dict]:
  rows = []
  for p in sorted((res / "shards").glob("*.csv")):
    with p.open() as f:
      rows += list(csv.DictReader(f))
  for r in rows:
    r["fell"] = r["fell"] == "True"
    for k in ("speed", "impulse", "dir_deg", "onset_k", "mu", "ahead", "max_tilt", "dev_final",
              "extra_steps_2s", "max_loaded_foot_slip", "patch_contact_ticks"):
      if r.get(k) not in (None, ""):
        r[k] = float(r[k])
  return rows


def band(rate: float) -> str:
  return "easy" if rate == 0 else "severe" if rate == 1 else "recoverable"


def push_cells(push):
  cells = defaultdict(list)
  for r in push:
    if r["impulse"] > 0:
      cells[(r["speed"], r["point"], r["dir_deg"], r["impulse"])].append(r)
  return cells


def fig_heatmap(push, out: Path):
  cells = push_cells(push)
  speeds = sorted({k[0] for k in cells})
  points = ["pelvis", "chest"]
  dirs = sorted({k[2] for k in cells})
  imps = sorted({k[3] for k in cells})
  fig, axs = plt.subplots(len(speeds), 2, figsize=(9, 3.4 * len(speeds)), squeeze=False)
  for i, v in enumerate(speeds):
    for j, pt in enumerate(points):
      ax = axs[i, j]
      Z = np.array([[np.mean([r["fell"] for r in cells[(v, pt, d, im)]]) for d in dirs]
                    for im in imps])
      ax.imshow(Z, cmap=SEQ, vmin=0, vmax=1, aspect="auto", origin="lower")
      for a in range(len(imps)):
        for b in range(len(dirs)):
          z = Z[a, b]
          if 0 < z < 1:
            ax.text(b, a, f"{z:.2f}"[1:], ha="center", va="center", fontsize=7,
                    color="#ffffff" if z > 0.55 else INK)
      ax.set_xticks(range(len(dirs)), [{0: "fwd", 90: "left", 180: "back", 270: "right"}.get(int(d),
                                         f"{int(d)}°") for d in dirs])
      ax.set_yticks(range(len(imps)), [f"{int(x)}" for x in imps])
      ax.set_title(f"{'standing' if v == 0 else f'walking {v:.1f} m/s'}, push at {pt}", loc="left")
      if j == 0:
        ax.set_ylabel("impulse (N·s, 0.1 s push)")
      ax.tick_params(length=0)
      for s in ax.spines.values():
        s.set_visible(False)
  fig.suptitle("Nominal-walker fall rate over 12 gait-phase onsets (white 0, dark 1; "
               "numbers = mixed cells)", x=0.01, ha="left", color=INK)
  fig.tight_layout()
  fig.savefig(out / "fig_push_fall_rate.png", dpi=150)
  plt.close(fig)


def fig_support(push, out: Path):
  """Walking: outcome per gait-phase onset for every mixed (recoverable) cell. Same push, same
  walking state up to the onset time: only the phase differs across a row."""
  cells = push_cells(push)
  mixed = sorted(k for k, rs in cells.items()
                 if k[0] > 0 and 0 < np.mean([r["fell"] for r in rs]) < 1)
  if not mixed:
    return
  ks = sorted({int(r["onset_k"]) for r in push})
  Z = np.array([[next(float(r["fell"]) for r in cells[c] if int(r["onset_k"]) == k) for k in ks]
                for c in mixed])
  sup = {int(r["onset_k"]): r["support"] for r in push if r["speed"] > 0}
  fig, ax = plt.subplots(figsize=(6.4, 0.22 * len(mixed) + 1.4))
  ax.imshow(Z, cmap=LinearSegmentedColormap.from_list("ff", ["#cce3fd", "#0e3d7e"]), aspect="auto",
            vmin=0, vmax=1)
  ax.set_yticks(range(len(mixed)), [f"{pt} {({0: 'fwd', 90: 'left', 180: 'back', 270: 'right'}).get(int(d), f'{int(d)}°')} "
                                    f"{int(im)} N·s" for (_, pt, d, im) in mixed], fontsize=7)
  ax.set_xticks(range(len(ks)), [f"{k * 40}\n{sup.get(k, '')}" for k in ks], fontsize=7)
  ax.set_xlabel("push onset after reference time (ms) / support at onset", fontsize=8)
  ax.tick_params(length=0)
  for sp in ax.spines.values():
    sp.set_visible(False)
  ax.set_title("Walking 0.6 m/s, mixed cells: dark = fell, light = recovered", loc="left")
  fig.tight_layout()
  fig.savefig(out / "fig_support_phase.png", dpi=150)
  plt.close(fig)


def fig_slip(slip, out: Path):
  fig, ax = plt.subplots(figsize=(5.2, 3.2))
  for c, v in zip(SERIES, sorted({r["speed"] for r in slip})):
    sel = [r for r in slip if r["speed"] == v]
    mus = sorted({r["mu"] for r in sel})
    y = [np.mean([r["fell"] for r in sel if r["mu"] == m]) for m in mus]
    ax.plot(mus, y, color=c, lw=2, marker="o", ms=4)
    ax.annotate(f"{v:.1f} m/s", (mus[0], y[0]), xytext=(-6, 0), textcoords="offset points",
                ha="right", va="center", color=INK2, fontsize=8)
  ax.set_xscale("log")
  ax.set_xlim(0.01, 1.3)
  ax.set_xlabel("patch friction μ (log)")
  ax.set_ylabel("fall rate over 12 placements")
  ax.grid(axis="y", color=GRID, lw=0.6)
  ax.set_title("Slip on a 0.6 m low-friction patch", loc="left")
  fig.tight_layout()
  fig.savefig(out / "fig_slip_fall_rate.png", dpi=150)
  plt.close(fig)


def video_cases(push, slip, out: Path):
  """Matched pairs: a fall and the next-lower impulse at the same state that did not fall."""
  idx = {(r["speed"], r["point"], r["dir_deg"], r["onset_k"], r["impulse"]): r
         for r in push}
  cases = []
  for v in sorted({r["speed"] for r in push}):
    for d in (90, 270, 0, 180):
      for k in (0, 6):
        key = lambda im: (v, "chest", float(d), float(k), float(im))
        imps = sorted({r["impulse"] for r in push if r["impulse"] > 0})
        fall_im = next((im for im in imps if key(im) in idx and idx[key(im)]["fell"]), None)
        if fall_im is None or imps.index(fall_im) == 0:
          continue
        ok_im = imps[imps.index(fall_im) - 1]
        for im, tag in ((ok_im, "survive"), (fall_im, "fall")):
          r = idx[key(im)]
          cases.append({**{k2: r[k2] for k2 in ("kind", "speed", "point", "dir_deg", "onset_k",
                                                 "impulse", "support")}, "tag": tag})
  for v in sorted({r["speed"] for r in slip}):
    sel = [r for r in slip if r["speed"] == v]
    for mu_f in sorted({r["mu"] for r in sel}):
      falls = [r for r in sel if r["mu"] == mu_f and r["fell"]]
      if falls:
        r = falls[0]
        ctrl = next(x for x in sel if x["mu"] == 1.0 and x["ahead"] == r["ahead"])
        for rr, tag in ((r, "fall"), (ctrl, "control_mu1")):
          cases.append({"kind": "slip", "speed": v, "mu": rr["mu"], "ahead": rr["ahead"], "tag": tag})
        break
  keys = sorted({k for c in cases for k in c})
  with (out / "video_cases.csv").open("w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(cases)
  return cases


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--res", default="results/1_walker_baselines/sumo/push_map")
  res = Path(ap.parse_args().res)
  rows = load(res)
  push = [r for r in rows if r["kind"] == "push"]
  slip = [r for r in rows if r["kind"] == "slip"]
  ref_falls = sum(r["fell"] for r in push if r["impulse"] == 0)
  cells = push_cells(push)
  bands = defaultdict(lambda: defaultdict(int))
  for (v, pt, d, im), rs in cells.items():
    bands[(v, pt)][band(np.mean([r["fell"] for r in rs]))] += 1

  lines = ["# Milestone 3 — baseline difficulty (nominal walker, no supervisor)", "",
           f"Trials: {len(push)} push rows ({sum(r['impulse'] > 0 for r in push)} pushed, "
           f"{len(push) - sum(r['impulse'] > 0 for r in push)} unpushed references; reference falls: "
           f"{ref_falls}), {len(slip)} slip rows.", "",
           "## Severity bands per (direction, impulse) cell over 12 gait-phase onsets", "",
           "| condition | easy | recoverable | severe |", "|---|---|---|---|"]
  for (v, pt), b in sorted(bands.items()):
    lines.append(f"| {'stand' if v == 0 else f'walk {v:.1f}'} / {pt} | {b['easy']} | "
                 f"{b['recoverable']} | {b['severe']} |")
  lines += ["", "## Fall threshold (lowest impulse with any fall / with all falls), N·s", "",
            "| condition | dir | first fall | always falls |", "|---|---|---|---|"]
  for v in sorted({k[0] for k in cells}):
    for pt in ("pelvis", "chest"):
      for d in sorted({k[2] for k in cells}):
        rates = {im: np.mean([r["fell"] for r in cells[(v, pt, d, im)]])
                 for (vv, pp, dd, im) in cells if (vv, pp, dd) == (v, pt, d)}
        first = min((im for im, z in rates.items() if z > 0), default=None)
        allf = min((im for im, z in rates.items() if z == 1), default=None)
        lines.append(f"| {'stand' if v == 0 else f'walk {v:.1f}'} / {pt} | {int(d)}° | "
                     f"{'-' if first is None else int(first)} | {'-' if allf is None else int(allf)} |")
  walk_lat = [r for r in push if r["speed"] > 0 and r["impulse"] > 0 and int(r["dir_deg"]) in (90, 270)]
  lines += ["", "## Walking 0.6 m/s, lateral pushes: fall rate by support at onset", "",
            "| push dir | LS | DS | RS |", "|---|---|---|---|"]
  for d in (90, 270):
    vals = []
    for s in ("LS", "DS", "RS"):
      sel = [r["fell"] for r in walk_lat if int(r["dir_deg"]) == d and r["support"] == s]
      vals.append(f"{np.mean(sel):.2f} (n={len(sel)})" if sel else "-")
    lines.append(f"| {d}° | " + " | ".join(vals) + " |")
  lines += ["", "## Slip patch", "", "| speed | " + " | ".join(f"μ={m:g}" for m in
                                                              sorted({r['mu'] for r in slip})) + " |",
            "|---|" + "---|" * len({r['mu'] for r in slip})]
  for v in sorted({r["speed"] for r in slip}):
    cells_s = []
    for m in sorted({r["mu"] for r in slip}):
      sel = [r for r in slip if r["speed"] == v and r["mu"] == m]
      slipv = np.nanmedian([r["max_loaded_foot_slip"] for r in sel])
      cells_s.append(f"{np.mean([r['fell'] for r in sel]):.2f} fall, slip {slipv:.2f} m/s")
    lines.append(f"| {v:.1f} | " + " | ".join(cells_s) + " |")
  no_contact = sum(1 for r in slip if r.get("patch_contact_ticks", 1) == 0)
  lines += ["", f"Slip rows with zero patch-contact ticks (placement missed): {no_contact}", ""]
  fig_heatmap(push, res)
  fig_support(push, res)
  fig_slip(slip, res)
  cases = video_cases(push, slip, res)
  lines += [f"Matched video cases written: {len(cases)} (video_cases.csv)", ""]
  (res / "REPORT.md").write_text("\n".join(lines))
  print("\n".join(lines))


if __name__ == "__main__":
  main()
