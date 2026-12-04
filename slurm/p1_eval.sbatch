#!/bin/bash
# Phase 1 evaluation of all estimators on held-out and walker-shift data.
#SBATCH -J hs-p1eval
#SBATCH -c 2
#SBATCH --mem=24G
#SBATCH -t 02:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=2
D=$HOME/orcd/scratch/hsafe_p1; O=results/5_safe_control_system/phase1_force_estimation
.venv/bin/python scripts/p1_eval.py --data $D/heldout $D/shift_torso_load --learned $O/learned_proprio $O/learned_hybrid --out $O
