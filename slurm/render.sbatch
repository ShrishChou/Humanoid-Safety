#!/bin/bash
# Render matched sweep cases to mp4 (EGL needs a GPU node).
#   CASES=results/1_walker_baselines/sumo/push_map/video_cases.csv sbatch slurm/render.sbatch
#SBATCH -J hs-render
#SBATCH -p mit_normal_gpu
#SBATCH -G l40s:1
#SBATCH -c 2
#SBATCH --mem=8G
#SBATCH -t 00:30:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl
.venv/bin/python scripts/render_cases.py --cases "${CASES:-results/1_walker_baselines/sumo/push_map/video_cases.csv}"
