#!/bin/bash
# Train the G1-Force-Movement force walker (~/G1-Force-Movement) on one L40S, logging to W&B.
# Reproduces that repo's recipe (train.py docstring):
#
#   STAGE=1      Humanoid-Bimanual-Reach-Flat-Unitree-G1 from scratch, torso DR off  (4096 envs, 4000 it)
#   STAGE=1p     same task resumed from a Stage-1 run, torso DR on                    (1024 envs, 10000 it)
#   STAGE=pa     person-aware walker (walker A, hsafe.train.person_aware) resumed from a torso-load run
#                                                                                      (1024 envs, 4000 it)
#
#   STAGE=1 RUN_NAME=g1fm-s1-seed0 sbatch slurm/g1fm_train.sbatch
#   STAGE=1p LOAD_RUN=<stage1 run dir> LOAD_CKPT=model_3999.pt RUN_NAME=g1fm-s1p-seed0 sbatch slurm/g1fm_train.sbatch
#   RESUME=1 (+ same STAGE/RUN_NAME) continues the newest run after the 6 h cap.
#
# Checkpoints: ~/G1-Force-Movement/logs/rsl_rl/humanoid_bimanual_reach/<date>_<run name>/model_*.pt
#SBATCH -J hs-g1fm
#SBATCH -p mit_normal_gpu
#SBATCH -G l40s:1
#SBATCH -c 8
#SBATCH --mem=64G
#SBATCH -t 06:00:00
#SBATCH -o logs/slurm/%x-%j.out
set -euo pipefail
G1FM=${G1FM:-$HOME/G1-Force-Movement}
cd "$G1FM"
source .venv/bin/activate
export MUJOCO_GL=egl
export WARP_CACHE_PATH=${TMPDIR:-/tmp}/warp_cache_${SLURM_JOB_ID:-local}   # per-job kernel cache (shared cache races between jobs)

STAGE=${STAGE:-1}
SEED=${SEED:-0}
ARGS=(--agent.seed "$SEED" --agent.logger wandb --agent.wandb-project humanoid-safety
      --agent.run-name "${RUN_NAME:-g1fm-s${STAGE}-seed${SEED}}")
case "$STAGE" in
  1)  export CARRY_TORSO_DR=0
      ARGS+=(--env.scene.num-envs "${NUM_ENVS:-4096}" --agent.max-iterations "${ITERS:-4000}") ;;
  1p) export CARRY_TORSO_DR=1
      ARGS+=(--env.scene.num-envs "${NUM_ENVS:-1024}" --agent.max-iterations "${ITERS:-10000}") ;;
  compliance) export CARRY_TORSO_DR=1
      ARGS+=(--env.scene.num-envs "${NUM_ENVS:-1024}" --agent.max-iterations "${ITERS:-3000}") ;;
  support) export CARRY_TORSO_DR=1
      ARGS+=(--env.scene.num-envs "${NUM_ENVS:-1024}" --agent.max-iterations "${ITERS:-4000}") ;;
  calm) export CARRY_TORSO_DR=1
      ARGS+=(--env.scene.num-envs "${NUM_ENVS:-1024}" --agent.max-iterations "${ITERS:-4000}") ;;
  pa) export CARRY_TORSO_DR=1
      ARGS+=(--env.scene.num-envs "${NUM_ENVS:-1024}" --agent.max-iterations "${ITERS:-4000}") ;;
  *)  echo "STAGE must be 1, 1p, pa, calm, support or compliance"; exit 1 ;;
esac
if [[ "${VIDEO:-0}" == "1" ]]; then   # periodic training videos -> <run dir>/videos/train
  ARGS+=(--video True --video-interval "${VIDEO_INTERVAL:-20000}" --video-length "${VIDEO_LENGTH:-400}")
fi
if [[ -n "${LOAD_RUN:-}" ]]; then
  ARGS+=(--agent.resume True --agent.load-run "^${LOAD_RUN}\$" --agent.load-checkpoint "^${LOAD_CKPT:?}\$")
elif [[ "${RESUME:-0}" == "1" ]]; then
  ARGS+=(--agent.resume True)
fi
nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv
python -c "import torch; print('torch', torch.__version__, 'cuda ok', torch.cuda.is_available())"
echo "HSAFE_ROBOT=${HSAFE_ROBOT:-g1}"
echo "stage=$STAGE CARRY_TORSO_DR=$CARRY_TORSO_DR args=${ARGS[*]}"
if [[ "$STAGE" == "pa" ]]; then
  python "$HOME/Humanoid-Safety/scripts/train_hsafe.py" Humanoid-PersonAware-Flat-Unitree-G1 "${ARGS[@]}"
elif [[ "$STAGE" == "compliance" ]]; then
  echo "compliance: COMPLIANCE_STAGE=${COMPLIANCE_STAGE:-1} COMPLIANCE_FORCE=${COMPLIANCE_FORCE:-true}"
  python "$HOME/Humanoid-Safety/scripts/train_hsafe.py" Humanoid-Compliance-Flat-Unitree-G1 "${ARGS[@]}"
elif [[ "$STAGE" == "support" ]]; then
  echo "support-recovery: CALM_SCALE=${CALM_SCALE:-10} SUPPORT_P_SUSTAINED=${SUPPORT_P_SUSTAINED:-0.3}"
  python "$HOME/Humanoid-Safety/scripts/train_hsafe.py" Humanoid-SupportRecovery-Flat-Unitree-G1 "${ARGS[@]}"
elif [[ "$STAGE" == "calm" ]]; then
  echo "CALM_SCALE=${CALM_SCALE:-10} CALM_ALPHA=${CALM_ALPHA:-1.0}"
  python "$HOME/Humanoid-Safety/scripts/train_hsafe.py" Humanoid-Calm-Flat-Unitree-G1 "${ARGS[@]}"
else
  python train.py Humanoid-Bimanual-Reach-Flat-Unitree-G1 "${ARGS[@]}"
fi
