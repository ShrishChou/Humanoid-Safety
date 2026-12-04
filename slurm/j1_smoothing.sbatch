#!/bin/bash
# J1 smoothing variants, one per array task. WALKER=<onnx> sbatch -a 0-7 slurm/j1_smoothing.sbatch
#SBATCH -J hs-j1
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 00:30:00
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
if [[ -n "${NAME:-}" ]]; then   # custom: NAME=calm-rf ALPHA=0.6 OBSERVE_RAW=1
  .venv/bin/python scripts/j1_smoothing.py --walker "$WALKER" --name "$NAME" --alpha "${ALPHA:-1.0}" \
    ${OBSERVE_RAW:+--observe-raw} --out "${OUT:-results/4_smooth_motion/filters_and_calm_walkers}"
else
  .venv/bin/python scripts/j1_smoothing.py --walker "$WALKER" --variant "$SLURM_ARRAY_TASK_ID" --out "${OUT:-results/4_smooth_motion/filters_and_calm_walkers}"
fi
