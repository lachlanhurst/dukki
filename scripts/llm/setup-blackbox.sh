#!/usr/bin/env bash
# Runs ON blackbox. Makes what tuning and converting Dukki's language model needs, all under
# ~/not_work/dukki/llm: two Python environments and the base model. Safe to re-run.
# See docs/llm-setup.md.
#
#   rsync -a scripts/llm/ lachlan@blackbox.local:not_work/dukki/llm/scripts/
#   ssh lachlan@blackbox.local 'tmux new -d -s llm-setup "bash ~/not_work/dukki/llm/scripts/setup-blackbox.sh 2>&1 | tee ~/not_work/dukki/llm/setup.log"'
#
# Two environments because the two jobs cannot share one. The card (RTX 5070 Ti) needs a recent
# PyTorch built for CUDA 12.8, and Rockchip's converter pins PyTorch 2.6.0, which does not know
# the card. So tuning runs on the card in `train-venv` and converting runs on the processor in
# `convert-venv`, which is fast enough for a half-billion-parameter model. Both use the
# converter's version of transformers, so that what one saves the other loads.
set -euo pipefail

source ~/not_work/dukki/env.sh
ROOT=~/not_work/dukki/llm
# Rockchip's rknn-llm at the commit the tag release-v1.3.1 names: the runtime on the robot is
# this release's, and a converter newer than the runtime makes a model the runtime refuses.
RKLLM_COMMIT=f7390530443bf84f0394255a449d7cbe81e69d1c
RKLLM_RAW="https://github.com/airockchip/rknn-llm/raw/${RKLLM_COMMIT}"
WHEEL=rkllm_toolkit-1.3.1-cp312-cp312-linux_x86_64.whl
TRANSFORMERS=5.8.0
BASE_REPO=Qwen/Qwen2.5-0.5B-Instruct
BASE_DIR="${ROOT}/models/Qwen2.5-0.5B-Instruct"

say() { printf '>> %s\n' "$*"; }

mkdir -p "${ROOT}"/{models,data,runs,packages}
cd "$ROOT"

# 1. Tuning, on the card.
if [[ ! -x train-venv/bin/python ]]; then
  say "making train-venv"
  uv venv --python 3.12 train-venv
fi
uv pip install --python train-venv/bin/python --index-url https://download.pytorch.org/whl/cu128 torch
uv pip install --python train-venv/bin/python "transformers==${TRANSFORMERS}" accelerate huggingface_hub safetensors
train-venv/bin/python - <<'EOF'
import torch, transformers
print("train-venv: torch", torch.__version__, "cuda", torch.cuda.is_available(),
      torch.cuda.get_device_name(0) if torch.cuda.is_available() else "-", "transformers", transformers.__version__)
EOF

# 2. Converting, on the processor.
if [[ ! -f "packages/${WHEEL}" ]]; then
  say "fetching the converter"
  curl -fsSL --retry 3 -o "packages/${WHEEL}.part" "${RKLLM_RAW}/rkllm-toolkit/packages/${WHEEL}"
  mv "packages/${WHEEL}.part" "packages/${WHEEL}"
  curl -fsSL --retry 3 -o packages/requirements.txt "${RKLLM_RAW}/rkllm-toolkit/packages/requirements.txt"
fi
sha256sum "packages/${WHEEL}"
if [[ ! -x convert-venv/bin/python ]]; then
  say "making convert-venv"
  uv venv --python 3.12 convert-venv
fi
# Rockchip's note for Python 3.12: without this, one of the converter's dependencies tries to
# build a CUDA extension.
export BUILD_CUDA_EXT=0
uv pip install --python convert-venv/bin/python -r packages/requirements.txt "packages/${WHEEL}"
convert-venv/bin/python -c "from rkllm.api import RKLLM; import torch, transformers; print('convert-venv: torch', torch.__version__, 'transformers', transformers.__version__, 'rkllm ok')"

# 3. The base model.
if [[ ! -f "${BASE_DIR}/config.json" ]]; then
  say "fetching ${BASE_REPO}"
  train-venv/bin/python - "$BASE_REPO" "$BASE_DIR" <<'EOF'
import sys
from huggingface_hub import snapshot_download
path = snapshot_download(sys.argv[1], local_dir=sys.argv[2])
print("fetched to", path)
EOF
fi
ls -la "$BASE_DIR"
say "done"
