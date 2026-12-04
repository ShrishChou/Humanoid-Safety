#!/bin/bash
# S2 scene benchmark: one (layout, seed) per array task, 12 layouts x 3 seeds = 36 tasks.
#   WALKER=<onnx> MODEL=results/2_person_avoidance/supervisor/model/outcome_net.pt OUT=results/3_furnished_scenes/push_benchmark sbatch -a 0-35 slurm/s2_scenes.sbatch
#SBATCH -J hs-s2
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 00:15:00
#SBATCH -o logs/slurm/%x-%A_%a.out
set -euo pipefail
cd "$SLURM_SUBMIT_DIR"
export OMP_NUM_THREADS=1
LAYOUTS=(house_living house_dining house_hallway factory_aisle factory_workcell factory_loading
         school_classroom school_hallway school_cafeteria sidewalk_street sidewalk_cafe sidewalk_construction)
L=${LAYOUTS[$((SLURM_ARRAY_TASK_ID / 3))]}
S=$((SLURM_ARRAY_TASK_ID % 3))
.venv/bin/python scripts/s2_scenes.py --walker "$WALKER" --model "$MODEL" --layout "$L" --seed "$S" --out "$OUT"
