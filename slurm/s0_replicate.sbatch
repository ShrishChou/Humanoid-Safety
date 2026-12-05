#!/bin/bash
# S0 benchmark (CPU array): OUT=results/6_safety_layer/s0 sbatch slurm/s0_run.sbatch
#SBATCH -J hs-s0rep
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=2G
#SBATCH -t 00:40:00
#SBATCH -a 0-31
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/s0_run.py --shard "$SLURM_ARRAY_TASK_ID" --nshards 32 --out results/6_safety_layer/s0_replicate_shift10ms --onset-shift 0.01
