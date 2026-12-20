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
#   scripts/compute/push-daemons.sh thinkd sayd autod   the duck's words written by a language
#                                                    model: run setup-llm.sh on the board and put
#                                                    the model and its openers there first
#                                                    (docs/llm-voice.md section 6)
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
#   SAYD_ARGS      arguments sayd starts with. Default: the voice made on the four big cores at once
#                  and kept loaded, which words written as they are said (thinkd) need, and a
#                  sentence said from its first 0.6 s on while the rest is made (below). Empty:
#                  none, sayd's own way (two small cores at the lowest priority, the network let
#                  go of after 20 s, a sentence made whole before it is said), which is enough
#                  for a duck that only says written phrases.
#   THINKD_ARGS    arguments thinkd starts with. Default: --temperature 0.6, which the model
#                  tuned without openers wants (below). Empty: none, its own defaults.
#   PADD_ARGS      arguments padd starts with. Default: --home-autonomy, a tap of the pad's middle
#                  button (PS on a PS4 pad) switches the duck on its own on and off, so a run can
#                  start with no computer and no network (below). Empty: none, and that button
#                  is upstream's flashlight, which Dukki does not have.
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
MAPD_SET="${MAPD_SET-motion.enabled=true project.max_range_m=3.0 track_correction_per_m=0.10 track_max_correction_rad=0.14 motion.radius_m=0.35 keyframe.min_hits=2 min_hit_frac=0.3 reloc_apart_m=0.3 reloc_apart_rad=1.0 reloc_probation_stops=2 project.drop_m=0.12 project.tall_m=0.15 walked_straight=1.1 odom_cal.forward_scale=0.9 walk.enabled=true}"
AUTOD_ARGS="${AUTOD_ARGS---no-body-pose --no-ball --no-laser --no-nap --survey-every-stop --lost-turn-rad 1.2 --turn-until-clear --plan-routes --react-m 0.35 --stop-m 0.10 --start-kick-s 0 --floor-like-mapper --hit-statuses 5,9 --hit-max-sigma-mm 5 --frame-lag-ms 50 --keen 0.6 --pace 0.9 --walk-turns --drop-m 0.40 --floor-derived-m 0.035 --head-imu-mount=0.09076,0.00183,0.99583,0.00917 --floor-plane-m 0.025 --status-socket /run/autod/status.sock --speak --talk 2 --muse-s 12 --see --see-hz 4 --see-looks 1 --see-score 0.55 --see-again-s 20 --see-gap-s 5 --remember --greet --say-socket /run/thinkd/think.sock --fresh-map}"
SAYD_ARGS="${SAYD_ARGS---make-cpus 4-7 --threads 4 --make-nice 5 --unload-after-s 3600 --words-only --first-part-s 0.6 --body-roll 0.14 --body-pitch 0.14 --body-z 0.015 --body-head-lift 0.52}"
THINKD_ARGS="${THINKD_ARGS---temperature 0.6}"
PADD_ARGS="${PADD_ARGS---home-autonomy}"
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
    thinkd)   echo think ;;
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
# odom_cal.forward_scale=0.9: the robot goes 0.9 of the forward distance robotd's odometry says.
# For the walk policy softJ 19492, whose odometry reads about 10 % long at the speeds the duck
# walks on its own (measured against a wall with the depth sensor and a tape, 12/12/2026); with
# nohopF 18493 in the walk slot take it out again (MAPD_SET without it): that one reads about 5 %
# long and its recordings map no better at 0.95 than at 1.0 (docs/mapping-study.md section 22).
# walk.enabled=true: a particle filter follows the robot between the stops, weighed against the
# map by every depth frame of the walk; its place is where the next stop's match is looked for,
# where a stop that is not believed is drawn, and the pose mapd gives out on the way. With it the
# limit on the turn a believed match may ask for is 8 degrees, not 5 (track_max_correction_rad
# 0.14, was 0.0873): at 5 a run ends with well-fitting stops refused for the turn, and the filter
# with them (two runs on the robot, 12/12/2026; docs/mapping-study.md section 23). Without the
# filter put the limit back to 0.0873: the wider one alone made the second run's map worse. A
# map saved with the filter on may not load in a mapd without it. Needs microduck dukki's mapd
# with the walk settings (maploc::mcl); an older one refuses the setting and would not start.
if [[ -n "$MAPD_SET" && " ${DAEMONS[*]} " == *" mapd "* ]]; then
  grep -q 'long = "set"' "${MICRODUCK_DIR}/mapd/src/main.rs" \
    || die "this mapd has no --set; push with MAPD_SET= for upstream's mapper"
  [[ "$MAPD_SET" != *walk.enabled* ]] || grep -q 'pub struct WalkConfig' "${MICRODUCK_DIR}/maploc/src/mapper.rs" \
    || die "this mapd has no walk filter; push with MAPD_SET set without walk.enabled"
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
# sayd and thinkd, as Dukki runs them. A reply the language model writes is made into sound a
# piece at a time while the model writes the next, so the voice has to be quick: all four big
# cores, a priority that only just gives way (nice 5, not 19), and the network kept loaded (it
# takes 2.6 s to load, which is longer than a reply takes to write). docs/llm-setup.md section 4
# has the timings these come from, and the check that the control loop misses no ticks for it.
#   --words-only          only the frames of a sentence with words in them are made, not the 0.7 s
#                         of silence the network puts in front: 0.15 to 0.2 s sooner a piece, and it
#                         starts on the word and not on a breath
#   --first-part-s 0.6    a sentence that has to be made is said from its first 0.6 s on, the rest
#                         made while that plays: the first word 1.25 s after a remark is asked
#                         for, at the middle of 28, where it was 1.7 s (18/12/2026), with no
#                         opener in front. On two big cores of its own, away from the model's
#                         (--make-cpus 6-7 --threads 2), it was slower, 1.47 s
#                         Both need the network's two halves beside it on the robot
#                         (scripts/speech/push-voice-halves.sh); without them sayd makes every
#                         sentence whole and says so in its log. docs/llm-voice.md section 9
#   --body-roll 0.14 --body-pitch 0.14 --body-z 0.015
#                         the body shifts its posture at the start of each phrase while the duck
#                         stands and talks (19/12/2026): asked 8 degrees, which is all robotd passes
#                         on, and a 15 mm crouch (20 mm gave 13 to 18 on the robot and was twice
#                         what was wanted; 10 mm gives none, and 15 gives 6 to 9). Of a lean held, the robot gives nine
#                         tenths forward and back and about 3 degrees of 8 to a side (lean test,
#                         19/12/2026). The crouch comes and goes with the phrases, and wants bodyB 20991 in the walk slot:
#                         bodyA leans and does not crouch, softJ 19492 ignores all three. The
#                         first sizes (0.10, 0.09, no crouch, eased in and out inside the
#                         sentence) could not be seen, nor the second (0.14, 0.12, no crouch)
#                         well enough. A robot falls more to a hard shove while it is crouched
#                         (policy-testing.md section 17). Each beat is a stroke on springs that
#                         then lets go, not a pose taken up and held (section 17.8).
#                         It needs this branch's robotd (dukki.bodySway).
#   --body-head-lift 0.52
#                         the head is raised to about level while the body moves (it stands
#                         looking some 13 degrees down, and 0.2 rad of command moved it 8), and by half
#                         of the body's lean forward on top: the walk network tips the head down
#                         with the trunk, on a head that already looks down for the floor's sake,
#                         and the duck talked staring at the floor (19/12/2026). robotd adds it
#                         to the head's pitch command and stops the look-around meanwhile. A loop
#                         that held the head where it pointed was tried first and hunted. 0.30
#                         and 0.40 were still too low for the user; past 0.45 needs the robotd
#                         that lets a body sway move the head by 0.7.
#                         docs/speech-setup.md section 3, docs/policy-testing.md section 17
#   thinkd --temperature 0.6
#                         the model tuned with no openers and stopped early, so that it writes
#                         sentences of its own (the owner's wish, 18/12/2026), makes sense more
#                         often at 0.6 than at thinkd's 0.8: about one of its own sentences in
#                         four or five is off, against two in five. docs/llm-voice.md section 8
if [[ -n "$SAYD_ARGS" && " ${DAEMONS[*]} " == *" sayd "* ]]; then
  [[ "$SAYD_ARGS" != *--make-nice* ]] || grep -q 'make_nice' "${MICRODUCK_DIR}/say/src/main.rs" \
    || die "this sayd has no --make-nice; push with SAYD_ARGS="
  [[ "$SAYD_ARGS" != *--first-part-s* ]] || grep -q 'first_part_s' "${MICRODUCK_DIR}/say/src/main.rs" \
    || die "this sayd has no --first-part-s; push with SAYD_ARGS="
  [[ "$SAYD_ARGS" != *--body-* ]] || grep -q 'body_roll' "${MICRODUCK_DIR}/say/src/main.rs" \
    || die "this sayd has no --body-roll; push with SAYD_ARGS set without the --body- arguments"
  if [[ "$SAYD_ARGS" == *--words-only* || "$SAYD_ARGS" == *--first-part-s* ]]; then
    ssh "$BOARD" 'test -s /opt/robot/speech/kitten/front.onnx -a -s /opt/robot/speech/kitten/decoder.onnx' \
      || say "NOTE: the voice network's two halves are not on the robot; sayd will make every sentence whole until scripts/speech/push-voice-halves.sh has run"
  fi
  mkdir -p "${STAGE}/systemd/sayd.service.d"
  cat > "${STAGE}/systemd/sayd.service.d/dukki.conf" <<EOF
# Installed by push-daemons.sh (SAYD_ARGS). Delete this file, systemctl daemon-reload and restart
# sayd for its own defaults.
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/sayd ${SAYD_ARGS}
EOF
fi
if [[ -n "$THINKD_ARGS" && " ${DAEMONS[*]} " == *" thinkd "* ]]; then
  mkdir -p "${STAGE}/systemd/thinkd.service.d"
  cat > "${STAGE}/systemd/thinkd.service.d/dukki.conf" <<EOF
# Installed by push-daemons.sh (THINKD_ARGS).
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/thinkd ${THINKD_ARGS}
EOF
fi

# padd, the gamepad. --home-autonomy: a tap of the middle button (PS) asks robotd for the duck on
# its own, on and then off, which is all `robotctl autonomous on|off` does; autod stands the robot
# up and goes, and with --fresh-map above starts from an empty map. The pad goes quiet as it
# switches on, and the robot greets; switched off, it coos and the pad drives. A tap only: the
# long hold that powers the pad off does nothing. It needs microduck dukki's padd; upstream's
# refuses the argument and would not start.
if [[ -n "$PADD_ARGS" && " ${DAEMONS[*]} " == *" padd "* ]]; then
  [[ "$PADD_ARGS" != *--home-autonomy* ]] || grep -q 'home_autonomy' "${MICRODUCK_DIR}/padd/src/main.rs" \
    || die "this padd has no --home-autonomy; push with PADD_ARGS= for upstream's pad"
  mkdir -p "${STAGE}/systemd/padd.service.d"
  cat > "${STAGE}/systemd/padd.service.d/dukki.conf" <<EOF
# Installed by push-daemons.sh (PADD_ARGS). Delete this file, systemctl daemon-reload and restart
# padd for its own defaults.
[Service]
ExecStart=
ExecStart=/opt/robot/daemon/current/bin/padd ${PADD_ARGS}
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
#   --fresh-map           the map is wiped each time somebody switches the duck on (robotctl
#                         autonomous on, the pad): every outing starts a map of its own from where
#                         the duck stands. The owner asked for it as the default (18/12/2026),
#                         having asked for a wipe before nearly every run. Not when autod starts
#                         with the switch already on (a restart mid-outing). To keep a map from one
#                         outing to the next, take this out; robotctl map wipe --yes still wipes
#                         by hand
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
#   --floor-derived-m 0.035 --head-imu-mount=...
#                         what is floor is judged by the kinematics as the robot itself corrects
#                         them: which way is up to the depth sensor from the head's own IMU
#                         (robotd.toml [head_imu] enabled = true, tofd's head_imu.stream) against
#                         the trunk's IMU and the head's joints, and how far the floor is from the
#                         sensor's own floor returns. A return 3.5 cm over that floor, within
#                         0.45 m, is an obstacle. On the robot from 12/12/2026 (first run: 2.7
#                         stops a minute, the plane alone 4.4 to 4.8).
#                         Measured on the recordings of 11 and 12/12: the sensor points 3 to 6.5
#                         degrees further down than its joints say and the floor is 2.5 to 3.5 cm
#                         further off, both steady within a run and different between runs, which
#                         is why no fixed offset suited. Replayed through the gate it stops as
#                         often as the plane at 2.5 cm (tilted head: 13 and 20 times against 15
#                         and 20, the offset 60 and 44; head as usual: 68 against 69, the offset
#                         66) and has the 6 cm thing from 0.6 m off as the plane does. It judges a
#                         frame only once it has both measures and while the head IMU is heard
#                         from; autod logs what it measures every 30 s ("the floor as measured").
#                         The mount is this robot's, from the same recordings:
#                         scripts/policy/head_imu_mount.py. To go back to the plane alone, take
#                         both arguments out
#   --floor-plane-m 0.025 behind that, for a frame the derived rule has nothing to say about (no
#                         head IMU): what is floor is judged by the plane each depth frame itself
#                         shows, and a return within 0.45 m of the sensor that stands 2.5 cm out
#                         of it is an obstacle (2 cm on the first run, 12/12/2026: keener than the
#                         offset had been on a head that pointed as usual, 92 times inside the
#                         stop distance replayed against 66; 2.5 cm 69). On trial from 12/12/2026
#                         in place of --floor-offset-m 0.02
#                         (09/12/2026: the floor read 2 cm low, so nothing under 5 to 6 cm was an
#                         obstacle and it fell twice over a lip of about 5 cm). The offset suited a
#                         head that points where its joints say; on the autonomy runs of
#                         11/12/2026 the head really pointed 2 to 6 degrees further down, the same
#                         floor read 0.6 cm low instead of 2.3, and 33 of 35 stops in four minutes
#                         were the offset's. Replayed, the plane makes 6 of those 35 (no offset: 2)
#                         and has a 6 cm thing on open floor inside the reaction distance from
#                         0.6 m away, where the offset had nothing until 0.25 m. A frame with no
#                         clean floor in it is judged by the margin alone. To go back:
#                         --floor-offset-m 0.02 in place of this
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
#   --remember            where the things the camera names are: each is put on mapd's map (a thing
#                         on the floor where the foot of its box meets the floor, a thing on a
#                         table or wall at the first wall the map has that way), kept in
#                         /var/lib/autod/things.json, and listed on the status socket for the
#                         dashboard's map. A remembered thing met again where it was, or a
#                         person or pet met somewhere else, gets a word of its own (sayd's
#                         saw_again and saw_moved lines: push sayd with it). Needs --see
#                         (docs/vision-setup.md section 8)
#   --greet               walk up to the people, cats and dogs the camera finds and greet them: a
#                         word on setting off, a walk to half a metre short of where the memory
#                         has them (round what the map knows is in the way), and a greeting
#                         there, looking up at a person. Each kind is left alone for three
#                         minutes after a visit (--greet-again-s 180), and somebody is walked
#                         up to only from within 3 m, found in three looks at 0.6 or better
#                         (--greet-score). sayd's approach, greet and missed lines: push sayd
#                         with it. Needs --remember (docs/vision-setup.md section 9)
#   --say-socket /run/thinkd/think.sock
#                         ask thinkd for the duck's words in sayd's place: a language model on
#                         the NPU writes each remark for the occasion, what the camera has in
#                         view and how the robot is, and sayd says it a piece at a time as it is
#                         written. A remark the model cannot answer goes to sayd's phrases as
#                         before. Push thinkd and sayd with it, and put the model on the board
#                         first (docs/llm-voice.md section 6); with no thinkd running the duck
#                         says nothing, so leave the argument out on a robot without one
# They need microduck dukki's autod; upstream's refuses the arguments and would not start.
if [[ -n "$AUTOD_ARGS" && " ${DAEMONS[*]} " == *" autod "* ]]; then
  grep -q 'status_socket' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --status-socket; push with AUTOD_ARGS= for upstream's brain"
  [[ "$AUTOD_ARGS" != *--floor-plane-m* ]] || grep -q 'floor_plane_m' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --floor-plane-m; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--floor-derived-m* ]] || grep -q 'floor_derived_m' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --floor-derived-m; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--fresh-map* ]] || grep -q 'fresh_map' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --fresh-map; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--speak* ]] || grep -q 'say_socket' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --speak; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--see* ]] || grep -q 'media_socket' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --see; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--remember* ]] || grep -q 'remember: bool' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --remember; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *--greet* ]] || grep -q 'greet: bool' "${MICRODUCK_DIR}/autod/src/main.rs" \
    || die "this autod has no --greet; push with AUTOD_ARGS set without it"
  [[ "$AUTOD_ARGS" != *think.sock* ]] || [[ -f "${MICRODUCK_DIR}/think/src/bin/thinkd.rs" ]] \
    || die "this checkout has no thinkd; push with AUTOD_ARGS set without --say-socket"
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
