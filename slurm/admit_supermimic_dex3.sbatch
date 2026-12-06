#!/bin/bash
# SuperMimic admission replay, one clip per task (CPU array): sbatch slurm/admit_supermimic.sbatch
#SBATCH -J hs-admit-smd3
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 00:30:00
#SBATCH -a 0-39
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/admit_supermimic.py --clip "$SLURM_ARRAY_TASK_ID" --model dex3
