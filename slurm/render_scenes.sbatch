#!/bin/bash
# Pictures + physics QA of every scene layout x seed (EGL needs a GPU node).
#   WALKER=<onnx> sbatch slurm/render_scenes.sbatch
#SBATCH -J hs-scenes
#SBATCH -p mit_normal_gpu
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=16G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl
.venv/bin/python scripts/scenes/render_scenes.py --walker "$WALKER" --seeds ${SEEDS:-0 1 2} ${LAYOUTS:+--layouts $LAYOUTS}
