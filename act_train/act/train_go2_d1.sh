#!/bin/bash
# Train ACT on the Go2 + D1 tabletop grasp dataset.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

source /ssd1/conda/bin/activate aloha

export CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES:-3}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/matplotlib-aloha}"
mkdir -p "${MPLCONFIGDIR}"

CKPT_DIR="${CKPT_DIR:-/ssd1/wjj/act_train/ckpt/go2_d1_tabletop}"
NUM_EPOCHS="${NUM_EPOCHS:-2000}"
BATCH_SIZE="${BATCH_SIZE:-8}"
SEED="${SEED:-0}"

mkdir -p "${CKPT_DIR}"

python3 imitate_episodes.py \
  --task_name sim_go2_d1_tabletop \
  --ckpt_dir "${CKPT_DIR}" \
  --policy_class ACT \
  --kl_weight 10 \
  --chunk_size 100 \
  --hidden_dim 512 \
  --batch_size "${BATCH_SIZE}" \
  --dim_feedforward 3200 \
  --num_epochs "${NUM_EPOCHS}" \
  --lr 1e-5 \
  --seed "${SEED}"
