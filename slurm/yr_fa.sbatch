#!/bin/bash
# Yield-and-resume, mode fa (CPU array): sbatch slurm/yr_fa.sbatch
#SBATCH -J hs-yr-fa
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 00:40:00
#SBATCH -a 0-15
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/yr_run.py --mode fa --shard "$SLURM_ARRAY_TASK_ID" --nshards 16
