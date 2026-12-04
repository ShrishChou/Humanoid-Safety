#!/bin/bash
# Supervisor training data (CPU). WALKER=<onnx> OUT=results/2_person_avoidance/supervisor/data [N=250 SEED_OFFSET=0] sbatch -a 0-31 slurm/s1_dataset.sbatch
#SBATCH -J hs-s1
#SBATCH -c 1
#SBATCH --mem=2G
#SBATCH -t 00:15:00
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/s1_dataset.py --walker "$WALKER" --shard "$SLURM_ARRAY_TASK_ID" --nshards "${NSHARDS:?}" \
  --n "${N:-250}" --seed-offset "${SEED_OFFSET:-0}" --out "$OUT" ${FOCUS:+--focus}
