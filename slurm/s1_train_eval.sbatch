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
.venv/bin/python scripts/s1_train.py --data results/2_person_avoidance/supervisor/data ${EXTRA_DATA:-} --heldout results/2_person_avoidance/supervisor/data_heldout --out results/2_person_avoidance/supervisor/model
export OMP_NUM_THREADS=1
.venv/bin/python scripts/s1_eval_e1.py --walker "$WALKER" --model results/2_person_avoidance/supervisor/model \
  --e1 results/2_person_avoidance/e1_redirection/torso_load --out results/2_person_avoidance/supervisor/eval
