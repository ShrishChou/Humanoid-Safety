#!/bin/bash
# Phase 1 learned estimator. INPUTS=proprio|hybrid sbatch slurm/p1_learn.sbatch
#SBATCH -J hs-p1learn
#SBATCH -G 1
#SBATCH -c 8
#SBATCH --mem=48G
#SBATCH -t 03:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
D=$HOME/orcd/scratch/hsafe_p1
.venv/bin/python scripts/p1_learn.py --data $D/train --val $D/heldout $D/shift_torso_load --inputs "$INPUTS" \
  --out results/5_safe_control_system/phase1_force_estimation/learned_$INPUTS --epochs "${EPOCHS:-12}"
