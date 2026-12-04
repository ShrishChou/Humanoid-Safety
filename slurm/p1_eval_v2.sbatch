#!/bin/bash
#SBATCH -J hs-p1eval2
#SBATCH -c 2
#SBATCH --mem=32G
#SBATCH -t 02:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=2
D=$HOME/orcd/scratch/hsafe_p1; O=results/5_safe_control_system/phase1_force_estimation
.venv/bin/python scripts/p1_eval.py --data $D/heldout_v2 $D/shift_reach \
  --learned $O/learned_proprio $O/learned_hybrid $O/learned_multiwalker --out $O
