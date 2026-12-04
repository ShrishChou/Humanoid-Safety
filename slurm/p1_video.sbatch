#!/bin/bash
# Phase 1 force-estimate videos (true / observer / learned arrows).
#SBATCH -J hs-p1video
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=16G
#SBATCH -t 00:45:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl
O=results/5_safe_control_system/phase1_force_estimation
.venv/bin/python scripts/p1_video.py --walker "$WALKER" --learned $O/learned_hybrid --out $O/videos
