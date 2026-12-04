#!/bin/bash
# Side-by-side videos (nominal | supervisor) of S2 failure cases. WALKER=<onnx> sbatch slurm/s2_render.sbatch
#SBATCH -J hs-s2render
#SBATCH -p mit_normal_gpu
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=16G
#SBATCH -t 01:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl
.venv/bin/python scripts/s2_render.py --walker "$WALKER"
