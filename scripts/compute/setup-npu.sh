#!/usr/bin/env bash
# Runs ON the Radxa CM4 (Armbian), as root. Installs Rockchip's NPU runtime, librknnrt.so, which
# mediad's detectors load to run a .rknn model on the RK3576's NPU. The runtime is a vendor file in
# no Debian suite: it is fetched from Rockchip's rknn-toolkit2 repository at a pinned tag and
# checked against its SHA-256. Safe to re-run. Needs the network. See docs/vision-setup.md.
#
#   scp scripts/compute/setup-npu.sh root@microduck.local:
#   ssh root@microduck.local bash setup-npu.sh            # install
#   ssh root@microduck.local bash setup-npu.sh --check    # what is there
#
# Not upstream's scripts/setup-npu.sh: that one also adds a device-tree overlay enabling the NPU
# node of the RK3566 (npu@fde40000), which is the wrong chip. On this board's image the RK3576's
# NPU node is enabled already and the vendor kernel has the driver; this script changes nothing
# under /boot. It leaves the same stamp file as upstream's, so either sees the other's install.
#
# The tag must match the toolkit the model was converted with (scripts/detector/build-things.sh)
# and microduck's pin, [workspace.metadata.rknpu] in its Cargo.toml: a runtime older than its
# model fails at rknn_init with a number and no explanation.
set -euo pipefail

RUNTIME=v2.3.2
SHA256=d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8
URL="https://raw.githubusercontent.com/airockchip/rknn-toolkit2/${RUNTIME}/rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so"
LIB=/usr/lib/librknnrt.so
STAMP=/usr/lib/librknnrt.version

say() { printf '>> %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

right() { [[ -f "$LIB" ]] && echo "${SHA256}  ${LIB}" | sha256sum -c --status; }

driver() {
  local version=""
  for file in /sys/kernel/debug/rknpu/version /proc/rknpu/version; do
    [[ -r "$file" ]] && version="$(cat "$file" 2>/dev/null)" && break
  done
  [[ -n "$version" ]] || version="$(dmesg 2>/dev/null | sed -n 's/.*RKNPU driver: v\([0-9.]*\).*/\1/p' | tail -1)"
  echo "${version:-not found}"
}

check() {
  echo "--- NPU driver (in the kernel): $(driver)"
  if right; then echo "--- runtime: ${LIB} ${RUNTIME} ok"
  elif [[ -f "$LIB" ]]; then echo "--- runtime: ${LIB} is there but is not the pinned ${RUNTIME} file"
  else echo "--- runtime: ${LIB} missing"; fi
  echo "--- detector models:"
  for set in /opt/robot/detector/*/current; do
    [[ -d "$set" ]] && echo "    ${set} -> $(readlink "$set"): $(ls "$set" | tr '\n' ' ')"
  done
  echo "--- mediad: $(systemctl is-active mediad 2>/dev/null || true)"
  journalctl -u mediad -b --no-pager -o cat 2>/dev/null | grep -E 'detector on the|will not start|will not load' | tail -3 | sed 's/^/    /' || true
}

if [[ "${1:-}" == "--check" ]]; then check; exit 0; fi
[[ $EUID -eq 0 ]] || die "run as root"

if right; then
  say "librknnrt.so ${RUNTIME} already installed"
else
  say "fetching librknnrt.so ${RUNTIME}"
  tmp="$(mktemp /tmp/librknnrt.XXXXXX)"; trap 'rm -f "$tmp"' EXIT
  curl -fsSL --retry 3 -o "$tmp" "$URL" || die "could not download ${URL}"
  echo "${SHA256}  ${tmp}" | sha256sum -c --status || die "the download is not the pinned file (SHA-256 differs)"
  install -m 644 "$tmp" "$LIB"
  printf '%s\n' "$RUNTIME" > "$STAMP"
  ldconfig
  say "installed ${LIB}"
fi
[[ "$(driver)" != "not found" ]] || say "WARNING: no NPU driver found in this kernel; a .rknn model will not load"
check
