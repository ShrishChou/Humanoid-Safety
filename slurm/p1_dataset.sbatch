#!/bin/bash
# Phase 1 disturbance-observer data. WALKER=<onnx> OUT=<dir> NSHARDS=64 N=50 [SEED_OFFSET] sbatch -a 0-63 slurm/p1_dataset.sbatch
#SBATCH -J hs-p1
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 00:30:00
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/p1_dataset.py --walker "$WALKER" --shard "$SLURM_ARRAY_TASK_ID" --nshards "${NSHARDS:?}" \
  --n "${N:-50}" --seed-offset "${SEED_OFFSET:-0}" --out "$OUT"
