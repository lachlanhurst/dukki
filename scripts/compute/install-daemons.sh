#!/usr/bin/env bash
# Runs ON the Radxa CM4 (Armbian, vendor kernel), as root. Installs a staged set of Microduck
# binaries, their systemd units and sysusers files in the layout upstream's install.sh produces,
# so the upstream unit files work unchanged and a later signed install simply replaces `current`.
# Normally run by push-daemons.sh from the Mac, which builds and stages the directory.
#
#   sudo bash install-daemons.sh <staged-dir> [operator]
#
# <staged-dir> holds bin/, and optionally systemd/*.service, systemd/sysusers.d/*.conf,
# emotions/ (robotd's shipped emotions, staged with robotd) and etc/phrases.txt (what sayd says,
# staged with sayd).
# [operator] is the login added to the `robot` group so robotctl reaches the sockets (default:
# duck). Safe to re-run: binaries and units are replaced, and only services whose unit was staged
# are restarted.
#
# Layout:
#   /opt/robot/daemon/hand/{bin,systemd,emotions}   this install ("hand": not signed, not from updaterd)
#   /opt/robot/daemon/current -> hand      what the unit files' ExecStart paths go through
#   /usr/local/bin/{robotctl,sayd} -> current/bin/...   the two that are typed at a shell
#   /etc/systemd/system/<unit>             copied, as install.sh does, not symlinked
#   /etc/robot/phrases.txt                 sayd's phrases; one edited on the board is kept
set -euo pipefail

STAGE="${1:?usage: install-daemons.sh <staged-dir> [operator]}"
OPERATOR="${2:-duck}"
INSTALL_DIR=/opt/robot/daemon
RELEASE="${INSTALL_DIR}/hand"

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

[[ $EUID -eq 0 ]] || die "run as root"
[[ -d "${STAGE}/bin" ]] || die "no ${STAGE}/bin"

# 1. Refuse to overwrite a release the updater installed: that one is signed and journaled, and
#    swapping `current` under it would leave updaterd's record describing something else.
if [[ -L "${INSTALL_DIR}/current" && "$(readlink "${INSTALL_DIR}/current")" != "hand" ]]; then
  die "${INSTALL_DIR}/current points at $(readlink "${INSTALL_DIR}/current"), not a hand install"
fi

# 2. Binaries, replaced one by one so a partial stage (say, only tofd) keeps the others.
install -d "${RELEASE}/bin" "${RELEASE}/systemd/sysusers.d"
for b in "${STAGE}"/bin/*; do
  install -m 0755 "$b" "${RELEASE}/bin/$(basename "$b")"
  say "installed bin/$(basename "$b")"
done
ln -sfn hand "${INSTALL_DIR}/current"
# The emotions, replaced as a set: a release ships them whole, and robotd reads them at startup,
# before the units below restart it.
if [[ -d "${STAGE}/emotions" ]]; then
  rm -rf "${RELEASE}/emotions"
  install -d "${RELEASE}/emotions"
  install -m 0644 "${STAGE}"/emotions/* "${RELEASE}/emotions/"
  say "installed emotions/ ($(ls "${RELEASE}/emotions" | grep -c '\.json$') emotions)"
fi

# The phrases sayd says, before the units below restart it. The shipped file replaces the one in
# /etc/robot only while that one is still a shipped file: phrases edited on the robot are the
# robot's own, as robotd.toml is.
if [[ -f "${STAGE}/etc/phrases.txt" ]]; then
  install -d /etc/robot
  if [[ ! -f /etc/robot/phrases.txt ]] \
      || cmp -s /etc/robot/phrases.txt "${RELEASE}/phrases.txt.shipped"; then
    install -m 0644 "${STAGE}/etc/phrases.txt" /etc/robot/phrases.txt
    say "installed /etc/robot/phrases.txt"
  elif ! cmp -s /etc/robot/phrases.txt "${STAGE}/etc/phrases.txt"; then
    say "/etc/robot/phrases.txt was edited here: kept (the shipped one is ${RELEASE}/phrases.txt.shipped)"
  fi
  install -m 0644 "${STAGE}/etc/phrases.txt" "${RELEASE}/phrases.txt.shipped"
fi

# 3. Accounts. sysusers files first, because the units name users that must exist before start.
shopt -s nullglob
for f in "${STAGE}"/systemd/sysusers.d/*.conf; do
  install -m 0644 "$f" "${RELEASE}/systemd/sysusers.d/$(basename "$f")"
  install -m 0644 "$f" "/usr/lib/sysusers.d/$(basename "$f")"
  say "installed sysusers.d/$(basename "$f")"
done
systemd-sysusers
if id "$OPERATOR" >/dev/null 2>&1 && getent group robot >/dev/null; then
  if id -nG "$OPERATOR" | tr ' ' '\n' | grep -qx robot; then
    say "${OPERATOR} already in the robot group"
  else
    usermod -aG robot "$OPERATOR"
    say "added ${OPERATOR} to the robot group (takes effect at their next login)"
  fi
fi

# 4. The tools typed at a shell on PATH through `current`, replacing a plain copy if one was put
#    there by hand: robotctl, and sayd, which is its own client (`sayd say`, `sayd remark`).
for tool in robotctl sayd thinkd; do
  if [[ -x "${RELEASE}/bin/${tool}" ]]; then
    ln -sfn "${INSTALL_DIR}/current/bin/${tool}" "/usr/local/bin/${tool}"
    say "/usr/local/bin/${tool} -> current/bin/${tool}"
  fi
done

# 5. Units: copy, enable, restart only what was staged.
units=()
for f in "${STAGE}"/systemd/*.service; do
  u="$(basename "$f")"
  install -m 0644 "$f" "${RELEASE}/systemd/${u}"
  install -m 0644 "$f" "/etc/systemd/system/${u}"
  units+=("$u")
  # Drop-ins staged with the unit (robotd's --fake override) replace whatever was there, so a
  # push without one removes a previous override rather than leaving it behind.
  rm -rf "/etc/systemd/system/${u}.d"
  if [[ -d "${STAGE}/systemd/${u}.d" ]]; then
    install -d "/etc/systemd/system/${u}.d"
    for c in "${STAGE}/systemd/${u}.d"/*.conf; do
      install -m 0644 "$c" "/etc/systemd/system/${u}.d/$(basename "$c")"
      say "installed ${u}.d/$(basename "$c")"
    done
  fi
done
if (( ${#units[@]} )); then
  systemctl daemon-reload
  for u in "${units[@]}"; do
    systemctl enable -q "$u"
    systemctl restart "$u"
    say "${u}: $(systemctl is-active "$u" || true)"
  done
fi

# 6. The voice bank, as a release's postinstall renders it: robotd plays its quacks from
#    /var/lib/robot/sounds and stays silent without one. Seeded from the SoC serial, so the voice
#    is this board's own. Idempotent: a bank already rendered for this seed is left alone.
if [[ -x "${RELEASE}/bin/sounds" ]]; then
  "${RELEASE}/bin/sounds" ensure-bank --dir /var/lib/robot/sounds | sed 's/^/   /'
  say "voice bank in /var/lib/robot/sounds"
fi

say "done"
