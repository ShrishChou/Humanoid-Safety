#!/bin/bash
# E1 redirection experiment (CPU array).
#   WALKER=sumo OUT=results/2_person_avoidance/e1_redirection/sumo sbatch slurm/e1_redirect.sbatch
#   WALKER=/path/to/policy.onnx OUT=results/e1_g1fm sbatch slurm/e1_redirect.sbatch
#SBATCH -J hs-e1
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=2G
#SBATCH -t 00:30:00
#SBATCH -a 0-7
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/e1_redirect.py --walker "${WALKER:-sumo}" --shard "$SLURM_ARRAY_TASK_ID" \
  --nshards "${NSHARDS:-8}" --out "${OUT:-results/2_person_avoidance/e1_redirection/sumo}"
