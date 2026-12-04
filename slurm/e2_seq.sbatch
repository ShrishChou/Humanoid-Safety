#!/bin/bash
# E2 command-sequence search (CPU). One shard per array task.
#   WALKER=<onnx> E1=results/2_person_avoidance/e1_redirection/torso_load OUT=results/2_person_avoidance/e2_sequence_search/torso_load sbatch slurm/e2_seq.sbatch
#SBATCH -J hs-e2
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=2G
#SBATCH -t 01:00:00
#SBATCH -a 0-15
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/e2_sequence_search.py --walker "$WALKER" --e1 "$E1" \
  --shard "$SLURM_ARRAY_TASK_ID" --nshards "${NSHARDS:-16}" --out "$OUT"
