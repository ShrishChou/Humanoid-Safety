#!/bin/bash
# Yield-and-resume, mode estimator (CPU array): sbatch slurm/yr_grid.sbatch
#SBATCH -J hs-yr-est
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 00:40:00
#SBATCH -a 0-31
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/yr_run.py --mode estimator --shard "$SLURM_ARRAY_TASK_ID" --nshards 32 --threshold 35 --configs "slow:v0:h0.8,soft:s0.7_all:h0.8,slow+soft:v0:s0.7_all:h0.8,slow:v0:h0.8:max0.5,slow:v0:h0.8:max0.9"
