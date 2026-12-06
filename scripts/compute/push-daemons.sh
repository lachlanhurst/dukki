#!/usr/bin/env bash
# Runs on the Mac. Cross-builds Microduck daemons from the firmware checkout, stages each binary
# with its upstream systemd unit and sysusers file, copies the stage to the board and runs
# install-daemons.sh there as root. A hand install for bring-up: unsigned, and not through
# updaterd, so the board does not need to be a dev board yet.
#
#   scripts/compute/push-daemons.sh                  robotctl and tofd (the default set)
#   scripts/compute/push-daemons.sh tofd             one daemon
#   ROBOTD_FAKE=1 scripts/compute/push-daemons.sh robotd   robotd with no servo bus (--fake)
#   scripts/compute/push-daemons.sh mediad           camera daemon; run setup-media.sh first
#   scripts/compute/push-daemons.sh sounds           voice generator; renders the voice bank
#   scripts/compute/push-daemons.sh mapd             onboard map; maps only with [map] enabled
#   MAPD_SET= scripts/compute/push-daemons.sh mapd   the same with upstream's mapper settings
#   DRY_RUN=1 scripts/compute/push-daemons.sh        build and stage only
#
# Environment:
#   MICRODUCK_DIR  firmware checkout (default: ../microduck beside this repo)
#   BOARD          ssh target for the install, needs root (default: root@microduck.local)
#   OPERATOR       login added to the `robot` group on the board (default: duck)
#   MAPD_SET       mapper settings mapd starts with, as space-separated key=value (mapd --set).
#                  Default: the set docs/mapping-study.md arrived at. Empty: none, upstream's mapper.
#   TOF_QUALITY    1 (default) builds tofd with its `quality` feature: the VL53L8CX also reports each
#                  range's sigma and signal, and tof.frame carries them (docs/mapping-study.md
#                  section 17). 0 builds it as upstream does, distance and status only.
#   CAMERA_ROTATE  mediad --rotate: how far the camera is mounted from upright, clockwise, 0, 90,
#                  180 or 270 (default: 0). Upstream's default is 90 for Pollen's head; the monitor
#                  and the web console both turn the picture back by this, so it must match the
#                  real mount or both show it on its side.
#
# Needs rustup's stable toolchain with the aarch64-unknown-linux-gnu target, cargo-zigbuild and
# zig (brew install rustup zig; cargo install cargo-zigbuild --locked). The .2.31 suffix pins the
# glibc floor, as upstream's `cargo board` alias does. The `tof` crate's C build prints
# "version '.2.31' in target triple ... is invalid" warnings while probing compiler flags; they
# are harmless, the vendored ST driver still links.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MICRODUCK_DIR="${MICRODUCK_DIR:-$(cd "${HERE}/../../../microduck" && pwd)}"
BOARD="${BOARD:-root@microduck.local}"
OPERATOR="${OPERATOR:-duck}"
DRY_RUN="${DRY_RUN:-0}"
ROBOTD_FAKE="${ROBOTD_FAKE:-0}"
CAMERA_ROTATE="${CAMERA_ROTATE:-0}"
TOF_QUALITY="${TOF_QUALITY:-1}"
MAPD_SET="${MAPD_SET-motion.enabled=true project.max_range_m=3.0 track_correction_per_m=0.10 track_max_correction_rad=0.0873 motion.radius_m=0.35 keyframe.min_hits=2 min_hit_frac=0.3 reloc_apart_m=0.3 reloc_apart_rad=1.0 reloc_probation_stops=2}"
TARGET=aarch64-unknown-linux-gnu
DAEMONS=("$@")
(( ${#DAEMONS[@]} )) || DAEMONS=(robotctl tofd)

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

# Homebrew's rustup does not put its proxies on PATH; use the toolchain directly if cargo is not.
if ! command -v cargo >/dev/null; then
  export PATH="${HOME}/.rustup/toolchains/stable-aarch64-apple-darwin/bin:${PATH}"
fi
command -v cargo-zigbuild >/dev/null || export PATH="${HOME}/.cargo/bin:${PATH}"
for t in cargo cargo-zigbuild zig; do command -v "$t" >/dev/null || die "missing ${t}"; done

# Binary name -> cargo package. The package directory also holds the binary's systemd/ files.
package_of() {
  case "$1" in
    robotctl) echo robotctl ;;
    sounds)   echo sounds ;;
    tofd)     echo tof ;;
    expressd) echo express ;;
    robotd|padd|mediad|mapd) echo "$1" ;;
    *) die "unknown daemon ${1}" ;;
  esac
}

pkgs=()
for d in "${DAEMONS[@]}"; do pkgs+=(-p "$(package_of "$d")"); done

# mediad links GStreamer and padd links libudev, so those two build against the board's own
# Debian arm64 packages, unpacked by upstream's cross-sysroot.sh. Kept outside TMPDIR, which macOS
# clears, beside the flashing downloads.
if [[ " ${DAEMONS[*]} " == *" mediad "* || " ${DAEMONS[*]} " == *" padd "* ]]; then
  export DUCK_SYSROOT="${DUCK_SYSROOT:-${HOME}/.microduck/duck-aarch64-sysroot}"
  sh "${MICRODUCK_DIR}/scripts/cross-sysroot.sh" --check >/dev/null 2>&1 \
    || sh "${MICRODUCK_DIR}/scripts/cross-sysroot.sh" >/dev/null
  export PKG_CONFIG_SYSROOT_DIR="$DUCK_SYSROOT"
  export PKG_CONFIG_LIBDIR="${DUCK_SYSROOT}/usr/lib/aarch64-linux-gnu/pkgconfig:${DUCK_SYSROOT}/usr/share/pkgconfig"
  export PKG_CONFIG_ALLOW_CROSS=1
  export RUSTFLAGS="${RUSTFLAGS:+$RUSTFLAGS }-L ${DUCK_SYSROOT}/usr/lib/aarch64-linux-gnu"
fi
# tofd asking the sensor for sigma and signal: Dukki's head bus carries the ToF and the BMI088 only, so
# it has the room upstream's shared bus may not. Needs microduck dukki's tof crate with the feature.
features=()
if [[ "$TOF_QUALITY" == "1" && " ${DAEMONS[*]} " == *" tofd "* ]]; then
  grep -q '^quality = ' "${MICRODUCK_DIR}/tof/Cargo.toml" \
    || die "this tof crate has no quality feature; push with TOF_QUALITY=0"
  features=(--features tof/quality)
fi
say "building ${DAEMONS[*]} in ${MICRODUCK_DIR} ($(git -C "$MICRODUCK_DIR" describe --always --dirty))"
(cd "$MICRODUCK_DIR" && cargo zigbuild --release --target "${TARGET}.2.31" "${pkgs[@]}" ${features[@]+"${features[@]}"})

STAGE="$(mktemp -d)"; trap 'rm -rf "$STAGE"' EXIT
mkdir -p "${STAGE}/bin" "${STAGE}/systemd/sysusers.d"
for d in "${DAEMONS[@]}"; do
  cp "${MICRODUCK_DIR}/target/${TARGET}/release/${d}" "${STAGE}/bin/"
  [[ "$d" != robotctl && "$d" != sounds ]] || continue   # a tool, no unit
  src="${MICRODUCK_DIR}/$(package_of "$d")/systemd"
  [[ -f "${src}/${d}.service" ]] || die "no ${src}/${d}.service"
  cp "${src}/${d}.service" "${STAGE}/systemd/"
  cp "${src}"/sysusers.d/*.conf "${STAGE}/systemd/sysusers.d/" 2>/dev/null || true
done
# The emotions robot.do plays (yes, no, excited on the pad's bumpers and Triangle) ship inside a
# release as emotions/, and robotd reads them from there once at startup.
if [[ " ${DAEMONS[*]} " == *" robotd "* ]]; then
  cp -R "${MICRODUCK_DIR}/robotd/emotions" "${STAGE}/emotions"
fi
# No servo bus yet: run robotd against a robot made of nothing, holding the startup pose.
if [[ "$ROBOTD_FAKE" == "1" && " ${DAEMONS[*]} " == *" robotd "* ]]; then
  mkdir -p "${STAGE}/systemd/robotd.service.d"
  cat > "${STAGE}/systemd/robotd.service.d/fake.conf" <<'EOF'
# Installed by push-daemons.sh ROBOTD_FAKE=1. Delete this file and restart robotd to use the bus.
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/robotd --socket /run/robotd.sock --fake --no-policy
EOF
fi
# mediad on this board, always: the ISP main path by name (setup-media.sh makes the link), the
# full sensor array cropped 16:9 in the ISP because the RK3576 driver's 1080p mode is a 39° crop,
# and no software exposure loop because the rkaiq engine owns exposure (camera-setup.md).
if [[ " ${DAEMONS[*]} " == *" mediad "* ]]; then
  mkdir -p "${STAGE}/systemd/mediad.service.d"
  cat > "${STAGE}/systemd/mediad.service.d/rk3576.conf" <<EOF
# Installed by push-daemons.sh. The RK3576 camera path; see microduck-unitree docs/camera-setup.md.
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/mediad --camera-device /dev/camera-main --full-frame --no-auto-exposure --rotate ${CAMERA_ROTATE}
EOF
fi
# mapd with Dukki's mapper settings (docs/mapping-study.md sections 8, 11, 13 and 16): depth frames
# from arriving at and leaving a stop join its keyframe, returns kept to 3 m, the limit on a match's
# correction grows with the distance walked since the last one believed, a tracked match needs
# 30 % of its scan on mapped walls, not half, a lost robot's place must be confirmed by a stop
# 0.3 m away or turned 1 rad, not by the same stop's second keyframe, and a join made on a search of
# the whole map is on probation until two later stops bear it out (section 19). They need microduck dukki's
# mapd with --set (the changed mapper); upstream's mapd refuses the argument and would not start.
if [[ -n "$MAPD_SET" && " ${DAEMONS[*]} " == *" mapd "* ]]; then
  grep -q 'long = "set"' "${MICRODUCK_DIR}/mapd/src/main.rs" \
    || die "this mapd has no --set; push with MAPD_SET= for upstream's mapper"
  sets=""; for kv in $MAPD_SET; do sets+=" --set ${kv}"; done
  mkdir -p "${STAGE}/systemd/mapd.service.d"
  cat > "${STAGE}/systemd/mapd.service.d/dukki.conf" <<EOF
# Installed by push-daemons.sh (MAPD_SET). Delete this file, systemctl daemon-reload and restart
# mapd for upstream's mapper settings; see the dukki repository's docs/mapping-study.md.
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/mapd${sets}
EOF
fi
# Every unit runs with SupplementaryGroups=robot, and upstream creates that group in updaterd's
# sysusers file, which is not installed here.
cp "${MICRODUCK_DIR}/updater/systemd/sysusers.d/robot.conf" "${STAGE}/systemd/sysusers.d/"
cp "${HERE}/install-daemons.sh" "${STAGE}/"
(cd "$STAGE" && find . -type f | sort | sed 's/^/   /')

if [[ "$DRY_RUN" == "1" ]]; then say "dry run: nothing copied"; exit 0; fi

REMOTE="/tmp/microduck-stage"
ssh "$BOARD" "rm -rf ${REMOTE} && mkdir -p ${REMOTE}"
scp -rq "${STAGE}/." "${BOARD}:${REMOTE}/"
ssh "$BOARD" "bash ${REMOTE}/install-daemons.sh ${REMOTE} ${OPERATOR} && rm -rf ${REMOTE}"
