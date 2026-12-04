#!/bin/bash
# Train the supervisor's outcome model, then evaluate it on the E1 benchmark.
#   WALKER=<onnx> sbatch slurm/s1_train_eval.sbatch
#SBATCH -J hs-s1train
#SBATCH -c 8
#SBATCH --mem=16G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=8
.venv/bin/python scripts/s1_train.py --data results/s1_data ${EXTRA_DATA:-} --heldout results/s1_heldout --out results/s1_model
export OMP_NUM_THREADS=1
.venv/bin/python scripts/s1_eval_e1.py --walker "$WALKER" --model results/s1_model \
  --e1 results/e1_torso_load --out results/s1_eval
