#!/bin/bash
# Phase 1: multi-walker learned estimator + re-predictions on the v2 evaluation sets.
#SBATCH -J hs-p1multi
#SBATCH -G 1
#SBATCH -c 8
#SBATCH --mem=64G
#SBATCH -t 03:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
D=$HOME/orcd/scratch/hsafe_p1; O=results/5_safe_control_system/phase1_force_estimation
VAL="$D/heldout_v2 $D/shift_reach $D/shift_torso_load"
for m in proprio hybrid; do
  .venv/bin/python scripts/p1_learn.py --predict-only --data $D/train --val $VAL --inputs $m --out $O/learned_$m
done
.venv/bin/python scripts/p1_learn.py --data $D/train $D/train_torso_load --val $VAL --inputs proprio --out $O/learned_multiwalker
