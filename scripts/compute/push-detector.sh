#!/usr/bin/env bash
# Runs on the Mac. Installs a built "things" detector model on the board, where mediad looks for
# it, and restarts mediad onto it. The model comes from scripts/detector/build-things.sh (run on
# blackbox); it is not in this repository and on no Hub repo, so this is the only way it arrives.
#
#   rsync -a lachlan@blackbox.local:not_work/dukki/detector/out/ ~/dukki-things/
#   scripts/compute/push-detector.sh ~/dukki-things
#
# <dir> holds things_detect.rknn (INT8, for the NPU) and things_detect.onnx (float, the CPU
# fallback mediad uses when the NPU runtime will not load). On the board they go to
#
#   /opt/robot/detector/things/releases/hand-<first 12 of the .rknn's SHA-256>/
#   /opt/robot/detector/things/current -> releases/hand-...
#
# the layout upstream's updater keeps for the duck's and the person's sets, so mediad's
# [things_detector] needs no model path. An earlier set stays in releases/ and going back is
# pointing `current` at it and restarting mediad. The NPU runtime is scripts/compute/setup-npu.sh,
# once per board. Whether the detector runs at all is [things_detector] enabled in
# /var/lib/robot/robotd.toml. See docs/vision-setup.md.
#
# Environment:
#   BOARD   ssh target, needs root (default: root@microduck.local)
set -euo pipefail

DIR="${1:?usage: push-detector.sh <dir with things_detect.rknn and things_detect.onnx>}"
BOARD="${BOARD:-root@microduck.local}"
ROOT=/opt/robot/detector/things

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

for f in things_detect.rknn things_detect.onnx; do
  [[ -f "${DIR}/${f}" ]] || die "no ${DIR}/${f}"
done
VERSION="hand-$(shasum -a 256 "${DIR}/things_detect.rknn" | cut -c1-12)"
say "things detector ${VERSION} -> ${BOARD}:${ROOT}"

ssh "$BOARD" "install -d -m 0755 ${ROOT}/releases/${VERSION}"
scp -q "${DIR}/things_detect.rknn" "${DIR}/things_detect.onnx" "${BOARD}:${ROOT}/releases/${VERSION}/"
[[ ! -f "${DIR}/things_detect.names" ]] || scp -q "${DIR}/things_detect.names" "${BOARD}:${ROOT}/releases/${VERSION}/"
[[ ! -f "${DIR}/check.json" ]] || scp -q "${DIR}/check.json" "${BOARD}:${ROOT}/releases/${VERSION}/"
ssh "$BOARD" "set -e
  chmod 0644 ${ROOT}/releases/${VERSION}/*
  ln -sfn releases/${VERSION} ${ROOT}/current
  ls -la ${ROOT} ${ROOT}/current/
  if systemctl is-active --quiet mediad; then
    systemctl restart mediad
    sleep 4
    journalctl -u mediad -n 40 --no-pager -o cat | grep -E 'detector|npu' | tail -5 || true
  fi"
say "done"
