#!/bin/bash
# Convert raw scene meshes (fetched by scripts/scenes/fetch_assets.py) and run CoACD collision decomposition.
#SBATCH -J hs-assets
#SBATCH -p mit_normal
#SBATCH -c 4
#SBATCH --mem=8G
#SBATCH -t 02:00:00
#SBATCH -a 0-7
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=4
.venv/bin/python scripts/scenes/process_assets.py --shard "$SLURM_ARRAY_TASK_ID" --nshards "${NSHARDS:-8}"
