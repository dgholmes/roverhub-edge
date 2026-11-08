#!/usr/bin/env bash
# Builds bms_reader and dds_topic_scan ON an edge device. Needs no root.
#
#   roverhub-edge/bms_reader/build.sh          # build (unpacks the SDK .deb once)
#   FORCE_UNPACK=1 .../build.sh                # re-unpack after an SDK pin bump
#
# The SDK's own instructions say to `sudo dpkg -i` the middleware .deb into
# /usr/local. We deliberately do not: the Jetson's sudo needs a password, and a
# system-wide install would put a second CycloneDDS beside the apt one and the
# ROS one already on these devices. `dpkg-deb -x` unpacks the identical payload
# into a user-owned prefix, and CMakeLists.txt sets an RPATH so the binaries
# find it at run time.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EDGE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
DIST_DIR="$EDGE_ROOT/vendor/dobot_quad_sdk/dist"
MW_HOME="${DOBOT_MW_HOME:-$HOME/.local/share/dobot-mw}"
MW_PREFIX="$MW_HOME/dobot_algs/middleware"
BUILD_DIR="${BUILD_DIR:-$SCRIPT_DIR/build}"

_say() { printf '  %-8s %-18s %s\n' "$1" "$2" "${3:-}"; }

arch="$(dpkg --print-architecture)"
deb="$(ls "$DIST_DIR"/dds-middleware-with-thirdparty_*_"$arch".deb 2>/dev/null | head -1 || true)"
if [ -z "$deb" ]; then
    _say FAIL deb "no dds-middleware-with-thirdparty_*_$arch.deb in $DIST_DIR"
    echo "  (is the vendor/dobot_quad_sdk submodule checked out on this device?)" >&2
    exit 1
fi
_say OK deb "$(basename "$deb")"

# Re-unpack when the .deb is newer than what we unpacked, so an SDK pin bump is
# picked up instead of silently building against the old middleware -- the exact
# class of drift that cost us two days in docs/audit/2026-10-16-*.md.
if [ -n "${FORCE_UNPACK:-}" ] || [ ! -f "$MW_PREFIX/lib/libdds_middleware.so" ] \
   || [ "$deb" -nt "$MW_PREFIX/lib/libdds_middleware.so" ]; then
    rm -rf "$MW_HOME"
    mkdir -p "$MW_HOME"
    dpkg-deb -x "$deb" "$MW_HOME"
    _say OK unpack "$MW_PREFIX"
else
    _say OK unpack "already current at $MW_PREFIX"
fi

[ -f "$MW_PREFIX/include/bms_state.hpp" ] || {
    _say FAIL headers "no bms_state.hpp under $MW_PREFIX/include"
    exit 1
}

cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR" -DDOBOT_MW_PREFIX="$MW_PREFIX" \
      -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "$BUILD_DIR" -j"$(nproc)" >/dev/null
_say OK build "$BUILD_DIR"

echo
echo "  $BUILD_DIR/bms_reader       --once | --hz N | --timeout-s N"
echo "  $BUILD_DIR/dds_topic_scan   --scan-s N"
echo
echo "Both need CYCLONEDDS_URI set the same way the bridge does:"
echo "  source $EDGE_ROOT/scripts/setup_dds_env.sh"
