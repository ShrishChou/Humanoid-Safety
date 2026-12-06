#!/bin/bash
# Score recorded streams (observer + constant-velocity surprise, with sensor faults): CTRL=<controller> sbatch -a 0-15 slurm/shadow_score.sbatch
#SBATCH -J hs-score
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 02:00:00
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/shadow_eval.py --stage score --controller "$CTRL" --shard "$SLURM_ARRAY_TASK_ID" --nshards 16 --faults none,dropout,freeze,bias,lag
