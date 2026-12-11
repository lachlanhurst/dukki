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
#   scripts/compute/push-daemons.sh autod            the duck on its own; idle until switched on
#                                                    (robotctl autonomous on|off)
#   scripts/compute/push-daemons.sh sayd             speech; run setup-speech.sh on the board for
#                                                    the model and espeak-ng (docs/speech-setup.md)
#   DRY_RUN=1 scripts/compute/push-daemons.sh        build and stage only
#
# Environment:
#   MICRODUCK_DIR  firmware checkout (default: ../microduck beside this repo)
#   BOARD          ssh target for the install, needs root (default: root@microduck.local)
#   OPERATOR       login added to the `robot` group on the board (default: duck)
#   MAPD_SET       mapper settings mapd starts with, as space-separated key=value (mapd --set).
#                  Default: the set docs/mapping-study.md arrived at. Empty: none, upstream's mapper.
#   AUTOD_ARGS     arguments autod starts with. Default: what Dukki leaves out of upstream's brain and
#                  asks of it (see below). Empty: none, upstream's brain.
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
MAPD_SET="${MAPD_SET-motion.enabled=true project.max_range_m=3.0 track_correction_per_m=0.10 track_max_correction_rad=0.0873 motion.radius_m=0.35 keyframe.min_hits=2 min_hit_frac=0.3 reloc_apart_m=0.3 reloc_apart_rad=1.0 reloc_probation_stops=2 project.drop_m=0.12 project.tall_m=0.15 walked_straight=1.1}"
AUTOD_ARGS="${AUTOD_ARGS---no-body-pose --no-ball --no-laser --no-nap --survey-every-stop --lost-turn-rad 1.2 --turn-until-clear --plan-routes --react-m 0.35 --stop-m 0.10 --start-kick-s 0 --floor-like-mapper --hit-statuses 5,9 --hit-max-sigma-mm 5 --frame-lag-ms 50 --keen 0.6 --pace 0.9 --walk-turns --drop-m 0.40 --floor-offset-m 0.02 --status-socket /run/autod/status.sock --speak --talk 2 --muse-s 12 --see --see-hz 4 --see-looks 1 --see-score 0.55 --see-again-s 20 --see-gap-s 5}"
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
    sayd)     echo say ;;
    robotd|padd|mediad|mapd|autod) echo "$1" ;;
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
# What Dukki says on which occasion: sayd's phrases, installed as /etc/robot/phrases.txt unless
# the one on the board has been edited there (install-daemons.sh).
if [[ " ${DAEMONS[*]} " == *" sayd "* ]]; then
  mkdir -p "${STAGE}/etc"
  cp "${MICRODUCK_DIR}/say/phrases.txt" "${STAGE}/etc/phrases.txt"
fi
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
# the whole map is on probation until two later stops bear it out (section 19), and a return more
# than 12 cm under the floor proves no floor (project.drop_m: as it was, the first tread down a
# flight of stairs is drawn as floor seen clear). project.tall_m: what stands 15 cm or more over
# the floor is voted off the map by a stop that saw through it at that height, not by one that
# saw the floor under it (as it was, a couch on legs is clear floor to every stop far enough back
# to see between the legs, and routes are planned through it). walked_straight: the line between
# two stops is drawn as floor walked on only when the walk was no more than 1.1 times the line
# and 0.1 m (as it was, every line is, through whatever a planned route went round). Both from
# the run of 08/12/2026, microduck docs/design/mapping-design.md section 2.2. They need microduck
# dukki's mapd with --set (the changed mapper); upstream's mapd refuses the argument and would
# not start.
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
# autod, the duck on its own, as Dukki runs it. It is idle until robotd's switch goes on (robotctl
# autonomous on; [autonomous] enabled for every boot). What the arguments are for:
#   --no-body-pose        a body pose makes robotd stand the robot on its stand network, which on Dukki
#                         only gets it up and shook when it did the standing
#   --no-ball --no-laser  robotd drives both with no obstacle check, and neither is set up on Dukki
#   --survey-every-stop   autod commands the head all the time, so robotd's own sweep ([idle]
#                         survey_yaw) never runs under it; without this only a goal reached is swept
#   --lost-turn-rad 1.2   lost, turn at least this far between two sweeps: mapd wants the confirming
#                         stop 1 rad from the first (reloc_apart_rad above)
#   --turn-until-clear    stopped by an obstacle, turn until the way ahead is clear and carry the walk
#                         on that way; as shipped a walk ends at its first wall, and in a small room
#                         the duck barely moves (first run, 06/12/2026: 2.4 m in six minutes)
#   --plan-routes         walk to floor the map has seen clear by a route round what it knows is in
#                         the way; as shipped goals are straight lines 1 to 3 m long (second run,
#                         06/12/2026: never left a 0.7 m corridor for the openings off it)
#   --no-nap              every sit costs the map its place: mapd cannot tell a sit from a carry
#   --react-m 0.35 --stop-m 0.10   the obstacle gate's distances from the beak, 0.45 and 0.15 as
#                         shipped: in a corridor 0.7 m wide the shipped ones are never out of reach
#   --start-kick-s 0      no 0.6 s of full speed at every start: Dukki's walk starts at 0.15 m/s, and
#                         at 0.5 m/s the kick is a 30 cm lunge
#   --floor-like-mapper   floor is what the mapper calls floor (sensor 3 degrees low, range along the
#                         optical axis); as shipped the floor half a metre ahead reads 3 to 5 cm high
#                         and stops the walk (third run, 07/12/2026: 11 of 22 stops, and the planner
#                         shut in a 1 m pocket by the memory of them)
#   --hit-statuses 5,9    an obstacle is a return of a status ST calls valid, and
#   --hit-max-sigma-mm 5  one the sensor itself is sure of. The top rows graze the floor a metre off
#                         and come back short and weak: 5 to 30 cm above clear floor half a metre
#                         ahead, sigma 10 to 20 mm where a wall's is 1 or 2 (fourth run, 07/12/2026:
#                         63 of 74 stops had no wall in the map within 45 cm; on open floor the gate
#                         read "slow down" 87 % of the time). Needs tofd's quality feature (above)
#   --frame-lag-ms 50     a depth frame is paired with the robot as it was 50 ms before the frame's
#                         stamp: the stamp is the read-out, the measurement the 66 ms before it, and
#                         a robot that nods as it steps reads the floor ahead 4 to 5 cm high at the
#                         stamp (fourth run: floor read as an obstacle 1.4 % of returns walking, 0.1 %
#                         with the lag; 30 to 70 ms all help, 50 is the flattest)
#   --keen 0.6            six times in ten a walk, or the survey after it, leads straight to the next
#                         walk; as shipped four walks in ten do, and the rest is standing and looking
#   --pace 0.9            on clear ground ask for at least 0.45 of the 0.5 m/s; as shipped a walk is at
#                         60 to 100 % of the top speed, less a third as the brain's energy runs down,
#                         and with no naps it stays down (fifth run, 07/12/2026: 0.22 m/s asked on
#                         average). Corners and anything within 0.35 m still slow it
#   --walk-turns          a turn of more than 40 degrees towards the next corner is walked, on a
#                         circle of 0.17 to 0.28 m radius, where the map has seen the floor it crosses
#                         clear for 0.3 m either side and nothing is within 0.35 m ahead; as shipped
#                         every such turn stops the walk (fifth run: 70 of them, 87 s; 29 were in
#                         floor open enough)
#   --drop-m 0.40         stop where floor that should be seen within 0.6 m is missing: nothing comes
#                         back, or it comes from more than 40 cm under the floor. As shipped the top
#                         of a stair is clear floor. Seated 0.4 m from the top of a real flight
#                         (07/12/2026) every row over the edge read the far side of the stairwell,
#                         0.4 to 1 m under the floor, and the rule stops for all of it; on flat floor
#                         it stops for nothing once in 48 minutes of the last three runs. At 0.12 it
#                         stopped for nothing nine times in 22 minutes (returns up to 0.25 m under
#                         the floor beside walls). A single step down is not seen. Floor missing
#                         0.6 to 1.0 m off stops nothing but slows the walk to 0.2 m/s and bears it
#                         towards where the floor still is (pad-walked at the stair, 07/12/2026: the
#                         warning came 0.66 to 0.88 m before where the walk was halted, the stop
#                         0.19 to 0.33 m; on the last flat run it slows 19 s of 492 s walking), and
#                         a drop stops the duck within 0.25 m either side of its way, a wall 0.12
#   --floor-offset-m 0.02 the floor reads 2 cm low within half a metre of this robot, so with the
#                         margin on top nothing under 5 to 6 cm high was an obstacle, and it fell
#                         twice over a lip of about 5 cm (08/12/2026). Returns within 0.35 m are
#                         raised by this before they are judged. Over that run it would have been
#                         stopped 1.9 s before the first fall, and it goes inside the stop distance
#                         51 more times in 379 s of walking, 27 of them just ahead of a stop it made
#                         anyway
#   --status-socket       what the brain is about, for scripts/policy/map_view.py
#   --speak               where the brain has a word for what is happening (the floor ending, lost,
#                         a hand on its head), ask sayd for one of that occasion's phrases; while
#                         sayd talks it has the beak and the quacks wait. With no sayd running the
#                         duck quacks as before (docs/speech-setup.md)
#   --talk 2              the brain's remarks twice as likely and half as far apart (6 s) as
#                         written: the user found the duck too quiet (11/12/2026)
#   --muse-s 12           never quiet for long: after 12 to 24 s with nothing said the duck
#                         says something about nothing in particular (the `musing` phrases),
#                         whatever it is doing. The first run with --talk 2 (talk1, 11/12/2026)
#                         still had silences of a minute: the brain speaks on events, and a duck
#                         surveying or standing has none
#   --see                 say what the camera sees: while the duck is on its own, mediad's `things`
#                         detector is asked for looks, and a thing it finds gets a word
#                         ("Hi dog."). Needs --speak, and
#                         [things_detector] switched on (docs/vision-setup.md); without it the
#                         duck sees nothing and the journal says so once
#   --see-hz 4            looks a second (as written 2): walking, a thing is often in view for
#                         less than the second two looks at 2 a second take
#   --see-looks 1         one look is enough (as written 2), and
#   --see-score 0.55      at this score (as written 0.5): with two looks running the talk1 run
#                         spoke of 8 things in 9 minutes. The price is a word now and then for a
#                         thing that is not there
#   --see-again-s 20      the same thing is not spoken of again for this long (as written 45)
#   --see-gap-s 5         nor anything seen within this long of the end of anything said (as
#                         written 8)
# They need microduck dukki's autod; upstream's refuses the arguments and would not start.
if [[ -n "$AUTOD_ARGS" && " ${DAEMONS[*]} " == *" autod "* ]]; then
  grep -q 'status_socket' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --status-socket; push with AUTOD_ARGS= for upstream's brain"
  [[ "$AUTOD_ARGS" != *--speak* ]] || grep -q 'say_socket' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --speak; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--see* ]] || grep -q 'media_socket' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --see; push with AUTOD_ARGS set without it"
  mkdir -p "${STAGE}/systemd/autod.service.d"
  cat > "${STAGE}/systemd/autod.service.d/dukki.conf" <<EOF
# Installed by push-daemons.sh (AUTOD_ARGS). Delete this file, systemctl daemon-reload and restart
# autod for upstream's brain; see microduck's docs/design/autonomous.md section 7.
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/autod ${AUTOD_ARGS}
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
