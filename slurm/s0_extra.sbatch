#!/bin/bash
# S0 follow-ups: contact anatomy + filter ablation (CPU array)
#SBATCH -J hs-s0x
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=6G
#SBATCH -t 00:40:00
#SBATCH -a 0-15
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/s0_extra.py --shard "$SLURM_ARRAY_TASK_ID" --nshards 16 --out results/6_safety_layer/s0_extra
