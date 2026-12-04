#!/bin/bash
# Phase 2-3 benchmark + videos for one policy. CKPT=<model.pt> NAME=<label> [SUITE=s3|phase3] [ablation env vars]
#SBATCH -J hs-p2eval
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=32G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
export MUJOCO_GL=egl HSAFE_ROBOT=g1_dex3 CALM_SCALE=3
export WARP_CACHE_PATH=${TMPDIR:-/tmp}/warp_cache_${SLURM_JOB_ID}
O=$HOME/Humanoid-Safety/results/5_safe_control_system/${OUTDIR:-phase2_support_recovery}
cd $HOME/G1-Force-Movement && source .venv/bin/activate
python $HOME/Humanoid-Safety/scripts/p2_eval.py --ckpt "$CKPT" --name "$NAME" --suite "${SUITE:-s3}" --out $O
