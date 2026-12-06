#!/bin/bash
# Render matched sweep cases to mp4 (EGL needs a GPU node).
#   sbatch slurm/shadow_render.sbatch
#SBATCH -J hs-shrender
#SBATCH -p mit_normal_gpu
#SBATCH -G l40s:1
#SBATCH -c 2
#SBATCH --mem=8G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl
.venv/bin/python scripts/shadow_render.py
