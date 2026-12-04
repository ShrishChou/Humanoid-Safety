#!/bin/bash
# Side-by-side walker comparison videos for chosen scene pushes.
#SBATCH -J hs-cmpvid
#SBATCH -G 1
#SBATCH -c 4
#SBATCH --mem=16G
#SBATCH -t 00:45:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export MUJOCO_GL=egl
WS="original=/home/shrishc/G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach/2026-12-03_13-40-36_g1fm-s1p-seed0/model_9999.onnx calm-r=/home/shrishc/G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach/2026-12-03_22-02-20_calm-r-seed0/model_3999.onnx calm-rf=/home/shrishc/G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach/2026-12-03_22-02-20_calm-rf-seed0/model_3999.onnx"
# the hallway push from the S2 fall video, both push directions, and a classroom push toward a student
.venv/bin/python scripts/compare_walkers_video.py --layout house_hallway --seed 0 --t-walk 2 --side 1 --impulse 30 --walkers $WS
.venv/bin/python scripts/compare_walkers_video.py --layout house_hallway --seed 0 --t-walk 4 --side -1 --impulse 30 --walkers $WS
.venv/bin/python scripts/compare_walkers_video.py --layout school_classroom --seed 1 --t-walk 4 --side 1 --impulse 30 --walkers $WS
.venv/bin/python scripts/compare_walkers_video.py --layout factory_workcell --seed 0 --t-walk 6 --side -1 --impulse 20 --onset 15 --walkers $WS
