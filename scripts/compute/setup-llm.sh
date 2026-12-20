#!/usr/bin/env bash
# Runs ON the Radxa CM4 (Armbian), as root. Fetches what a small language model on the NPU needs
# and nothing on the board carries: Rockchip's RKLLM runtime (librkllmrt.so, a vendor blob from
# airockchip/rknn-llm at a pinned commit) and one or more models already converted for the RK3576,
# from the Hugging Face Hub at pinned revisions. Everything goes under /opt/robot/llm and is
# checked against its SHA-256. Nothing is put in /usr/lib and no daemon is touched: this is for
# the bench programs of microduck's `think` crate. Safe to re-run. Needs the network.
# See docs/llm-setup.md.
#
#   scp scripts/compute/setup-llm.sh root@microduck.local:
#   ssh root@microduck.local bash setup-llm.sh                 # the runtime and every model
#   ssh root@microduck.local bash setup-llm.sh qwen3-0.6b      # the runtime and the models named
#   ssh root@microduck.local bash setup-llm.sh --check         # what is there
#
# The models are other people's conversions, not ours: the training box makes our own once there
# is a model of ours to convert (docs/llm-setup.md).
set -euo pipefail

DIR=/opt/robot/llm

# The runtime. The commit is the one the tag release-v1.3.1 names.
RUNTIME_COMMIT=f7390530443bf84f0394255a449d7cbe81e69d1c
RUNTIME_URL="https://github.com/airockchip/rknn-llm/raw/${RUNTIME_COMMIT}/rkllm-runtime/Linux/librkllm_api/aarch64/librkllmrt.so"
RUNTIME_SHA=f25e9b099db08aaacd0a3ac62b4697d3951d6ae61ae41ea09f6702cfa89eb32c

# name|Hub repository|revision|path in it|sha256
# All 4-bit weights with 16-bit activations (w4a16), the form Rockchip's own figures say is the
# fastest on this chip.
MODELS=(
  "qwen3-0.6b|RKNNAI/RK3576-LLM-Qwen3-0.6B|cd43990eaf6e2b2cfd40391d06a8fdf1bc0ebd1b|Qwen3-0.6B-w4a16-2-1024/Qwen3-0.6B.rkllm|ccaa2013808fb7d5a0e684c9506978543df5ebe4af86a677d4d5c52a2a15c5c8"
  "minicpm4-0.5b|HanzoHuang/MiniCPM4-0.5B-RKLLM|8528f3eed2200f32e52334c84ec58bd619c38d55|RK3576/MiniCPM4-0.5B_RK3576_w4a16_g128.rkllm|34060c78f36ee6ac2a772d5353d32d700fe940ea48564f083b8665a85fdc499c"
  "qwen2.5-0.5b-instruct|wuweidong0107/Qwen2.5-0.5B-Instruct-rk3576-1.2.3|a15cb894b4d5f0cf80320135ef3333b9ea9c86aa|Qwen2.5-0.5B-Instruct-rk3576-1.2.3.rkllm|24adbfa05a2b27496759f6884eaedb75d050b1fc705e724c838043169b7ac633"
)

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

right() { [[ -f "$1" ]] && echo "$2  $1" | sha256sum -c --status; }

check() {
  echo "--- NPU driver: $(cat /sys/kernel/debug/rknpu/version 2>/dev/null || echo unknown)"
  if right "${DIR}/lib/librkllmrt.so" "$RUNTIME_SHA"; then echo "--- runtime: ${DIR}/lib/librkllmrt.so  ok"
  else echo "--- runtime: missing or not the pinned file"; fi
  echo "--- models in ${DIR}/models:"
  for entry in "${MODELS[@]}"; do
    IFS='|' read -r name _ _ _ sum <<<"$entry"
    if right "${DIR}/models/${name}.rkllm" "$sum"; then
      echo "    ${name}  ok  $(du -h "${DIR}/models/${name}.rkllm" | cut -f1)"
    else echo "    ${name}  missing or not the pinned file"; fi
  done
  echo "--- free: $(df -h --output=avail "${DIR}" 2>/dev/null | tail -1 | tr -d ' ') on disk, $(awk '/MemAvailable/ {printf "%d MB", $2/1024}' /proc/meminfo) of memory"
}

# The pinned file at `url` into `path`, by way of a `.part` beside it that a second run carries on.
fetch() {
  local url="$1" path="$2" sum="$3"
  if right "$path" "$sum"; then say "$(basename "$path") already there"; return; fi
  say "fetching $(basename "$path")"
  curl -fL --retry 5 --retry-delay 2 -C - -sS -o "${path}.part" "$url"
  right "${path}.part" "$sum" || { rm -f "${path}.part"; die "$(basename "$path") is not the pinned file (SHA-256 differs)"; }
  mv "${path}.part" "$path"
}

if [[ "${1:-}" == "--check" ]]; then check; exit 0; fi
[[ $EUID -eq 0 ]] || die "run as root"

install -d "${DIR}/lib" "${DIR}/models"
fetch "$RUNTIME_URL" "${DIR}/lib/librkllmrt.so" "$RUNTIME_SHA"

for entry in "${MODELS[@]}"; do
  IFS='|' read -r name repo revision path sum <<<"$entry"
  if [[ $# -gt 0 ]] && ! printf '%s\n' "$@" | grep -qx "$name"; then continue; fi
  fetch "https://huggingface.co/${repo}/resolve/${revision}/${path}" "${DIR}/models/${name}.rkllm" "$sum"
done
chmod -R a+rX "$DIR"
check
say "done"
