#!/bin/bash
# Record shadow-mode measurement streams: CTRL=dex3|sumo|apex|supermimic KIND=clean|disturbed NSH=<n> sbatch -a 0-<n-1> slurm/shadow_streams.sbatch
#SBATCH -J hs-streams
#SBATCH -p mit_normal
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
.venv/bin/python scripts/shadow_streams.py --controller "$CTRL" --kind "$KIND" --shard "$SLURM_ARRAY_TASK_ID" --nshards "$NSH"
