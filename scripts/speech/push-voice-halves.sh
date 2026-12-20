#!/usr/bin/env bash
# Runs on the Mac. Cuts the voice network that is on the robot in two and puts the halves beside
# it, which is what `sayd --words-only` and `sayd --first-part-s` need (docs/llm-voice.md section
# 9): front.onnx, the text to frames, and decoder.onnx, frames to sound. With them sayd makes only
# the frames of a sentence that have words in them, and can start saying a sentence while the
# rest of it is made. Without them it makes every sentence whole, as before, and says so in its
# log.
#
#   scripts/speech/push-voice-halves.sh                 # the robot at root@microduck.local
#   BOARD=root@192.168.20.41 scripts/speech/push-voice-halves.sh
#
# The cut is done here and not on the robot because it needs the `onnx` Python package, which
# the robot has no use for otherwise: a virtual environment for it is made once in
# ~/.cache/dukki-voice (VENV to put it elsewhere). The network is the one setup-speech.sh
# installed; it is fetched from the robot, so the halves are of the graph the robot has.
# Safe to re-run. sayd is restarted at the end if it is running.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOARD="${BOARD:-root@microduck.local}"
VENV="${VENV:-${HOME}/.cache/dukki-voice}"
DIR=/opt/robot/speech/kitten

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

if [[ ! -x "${VENV}/bin/python" ]]; then
  say "making ${VENV} (onnx, onnxruntime, numpy)"
  python3 -m venv "$VENV"
  "${VENV}/bin/pip" install --quiet onnx onnxruntime numpy
fi

WORK="$(mktemp -d)"; trap 'rm -rf "$WORK"' EXIT
say "fetching the network from ${BOARD}:${DIR}"
scp -q "${BOARD}:${DIR}/config.json" "${BOARD}:${DIR}/voices.npz" "${WORK}/"
graph="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["model_file"])' "${WORK}/config.json")"
scp -q "${BOARD}:${DIR}/${graph}" "${WORK}/"
[[ "$graph" == kitten_tts_nano_v0_8.onnx ]] \
  || die "the robot has ${graph}; voice_split.py knows where to cut kitten_tts_nano_v0_8.onnx only"

say "cutting ${graph}"
"${VENV}/bin/python" "${HERE}/voice_split.py" --model "$WORK" --cut-only >/dev/null
[[ -s "${WORK}/front.onnx" && -s "${WORK}/decoder.onnx" ]] || die "the cut made no halves"

say "installing front.onnx and decoder.onnx in ${BOARD}:${DIR}"
scp -q "${WORK}/front.onnx" "${WORK}/decoder.onnx" "${BOARD}:${DIR}/"
ssh "$BOARD" "chmod a+r ${DIR}/front.onnx ${DIR}/decoder.onnx
  if systemctl is-active -q sayd; then systemctl restart sayd && echo '>> sayd restarted'; fi"
say "done"
