#!/bin/bash
# Film yield-and-resume cases (EGL needs a GPU node): sbatch slurm/yr_render.sbatch
#SBATCH -J hs-yrrender
#SBATCH -p mit_normal_gpu
#SBATCH -G 1
#SBATCH -c 2
#SBATCH --mem=8G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl OMP_NUM_THREADS=1
.venv/bin/python scripts/yr_render.py
