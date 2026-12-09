#!/usr/bin/env bash
# Runs ON the Radxa CM4 (Armbian), as root. Installs what sayd, the speech daemon, needs from the
# board and a release does not carry: espeak-ng (the phonemizer, from Debian) and the
# text-to-speech model, KittenTTS 0.8 nano (Apache-2.0), fetched from the Hugging Face Hub at a
# pinned revision into /opt/robot/speech/kitten and checked against its SHA-256. Safe to re-run:
# what is already there and right is left alone. Needs the network. See docs/speech-setup.md.
#
#   scp scripts/compute/setup-speech.sh root@microduck.local:
#   ssh root@microduck.local bash setup-speech.sh            # install
#   ssh root@microduck.local bash setup-speech.sh --check    # what is there
#
# sayd itself comes with scripts/compute/push-daemons.sh sayd, before or after this.
set -euo pipefail

REPO=KittenML/kitten-tts-nano-0.8-fp32
REVISION=e73cfb095bd949c786ccdcf3b8ab04eb36c47442
DIR=/opt/robot/speech/kitten
# name:sha256
FILES=(
  config.json:b66006ccbeccd4de5fc3c9272059c47f5725df7215fd889785c03602652fab64
  kitten_tts_nano_v0_8.onnx:320564d2615f235de972ca27a7f39551c94185cfa24ca85b07a29084135f1e5e
  voices.npz:8aa7cee235abb0739cb51e6559685f65a4dacd95568833d05699b1633f519b3f
)

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

right() { [[ -f "$1" ]] && echo "$2  $1" | sha256sum -c --status; }

check() {
  echo "--- espeak-ng: $(espeak-ng --version 2>/dev/null || echo missing)"
  echo "--- ONNX Runtime: $(ls /usr/local/lib/libonnxruntime.so.* 2>/dev/null | tr '\n' ' ')"
  echo "--- model in ${DIR}:"
  for entry in "${FILES[@]}"; do
    if right "${DIR}/${entry%%:*}" "${entry##*:}"; then echo "    ${entry%%:*}  ok"
    else echo "    ${entry%%:*}  missing or not the pinned file"; fi
  done
  echo "--- sayd: $(systemctl is-active sayd 2>/dev/null || true)"
  if [[ -S /run/sayd/say.sock ]]; then /opt/robot/daemon/current/bin/sayd status 2>&1 | sed 's/^/    /'; fi
}

if [[ "${1:-}" == "--check" ]]; then check; exit 0; fi
[[ $EUID -eq 0 ]] || die "run as root"

if command -v espeak-ng >/dev/null; then
  say "espeak-ng already installed"
else
  say "installing espeak-ng"
  apt-get install -y --no-install-recommends espeak-ng
fi

install -d "$DIR"
for entry in "${FILES[@]}"; do
  name="${entry%%:*}"; sum="${entry##*:}"
  if right "${DIR}/${name}" "$sum"; then
    say "${name} already there"
    continue
  fi
  say "fetching ${name}"
  curl -fsSL --retry 3 -o "${DIR}/${name}.part" \
    "https://huggingface.co/${REPO}/resolve/${REVISION}/${name}"
  right "${DIR}/${name}.part" "$sum" || die "${name} is not the pinned file (SHA-256 differs)"
  mv "${DIR}/${name}.part" "${DIR}/${name}"
done
chmod -R a+rX /opt/robot/speech

# A sayd already running has refused every sentence it could not make; start it afresh.
if systemctl is-active -q sayd 2>/dev/null; then
  systemctl restart sayd
  say "sayd restarted"
fi
check
say "done"
