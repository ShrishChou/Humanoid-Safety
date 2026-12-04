#!/bin/bash
# Compliance benchmark + videos. CKPT=<model.pt> NAME=<label> COMPLIANCE_STAGE=1|2|3 [COMPLIANCE_FORCE] sbatch ...
#SBATCH -J hs-ceval
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=32G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
export MUJOCO_GL=egl HSAFE_ROBOT=g1_dex3 CALM_SCALE=3
export WARP_CACHE_PATH=${TMPDIR:-/tmp}/warp_cache_${SLURM_JOB_ID}
cd $HOME/G1-Force-Movement && source .venv/bin/activate
cd $HOME/Humanoid-Safety
python scripts/compliance_eval.py --ckpt "$CKPT" --name "$NAME" --out results/5_safe_control_system/compliance_stage${COMPLIANCE_STAGE:-1}
