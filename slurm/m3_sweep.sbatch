#!/bin/bash
# Milestone 3 baseline sweep (CPU, deterministic). One shard per array task; merge with
# scripts/m3_report.py afterwards.
#   sbatch slurm/m3_sweep.sbatch                # writes results/1_walker_baselines/sumo/push_map/shards/*.csv
#   OUT=results/m3_v2 sbatch slurm/m3_sweep.sbatch
#SBATCH -J hs-m3
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=2G
#SBATCH -t 00:30:00
#SBATCH -a 0-9
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/m3_push_sweep.py --walker "${WALKER:-sumo}" --shard "$SLURM_ARRAY_TASK_ID" \
  --nshards "${NSHARDS:-10}" --out "${OUT:-results/1_walker_baselines/sumo/push_map}"
