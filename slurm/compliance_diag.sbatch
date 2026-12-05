#!/bin/bash
#SBATCH -J hs-cdiag
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=32G
#SBATCH -t 00:40:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
export MUJOCO_GL=egl HSAFE_ROBOT=g1_dex3 CALM_SCALE=5 COMPLIANCE_STAGE=${COMPLIANCE_STAGE:-3}
export NAN_DUMP=${NAN_DUMP:-}
export WARP_CACHE_PATH=${TMPDIR:-/tmp}/warp_cache_${SLURM_JOB_ID}
cd $HOME/G1-Force-Movement && source .venv/bin/activate
cd $HOME/Humanoid-Safety
python scripts/compliance_diag.py --ckpt "$CKPT" ${DIAG_ARGS:-}
