#!/usr/bin/env bash
#
# Check whether Dobot has published a newer SDK than our vendored submodule pin.
#
#   roverhub-edge/scripts/check_sdk_update.sh
#
# Read-only: fetches upstream refs into the submodule but never changes the
# checked-out commit or the pin. Printing the upgrade procedure is as far as it
# goes -- an SDK bump changes robot behaviour and must be a deliberate, reviewed
# act, not a side effect of running a status check.
#
# Overridable: SDK_PATH.

set -uo pipefail

_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_EDGE="$(cd "$_script_dir/.." && pwd)"
SDK_PATH="${SDK_PATH:-$LOCAL_EDGE/vendor/dobot_quad_sdk}"

# Ask git whether this is a repo, rather than testing for a `.git` directory.
# A submodule's `.git` is a DIRECTORY when cloned in the older embedded style but
# a FILE (a gitlink: "gitdir: ../../.git/modules/...") when created by a modern
# `git submodule update --init`. A `-d` test therefore passes on one machine and
# fails on another for the same valid checkout -- found the hard way: this check
# passed on the dev box and rejected the Jetson's perfectly good submodule.
if ! git -C "$SDK_PATH" rev-parse --git-dir >/dev/null 2>&1; then
    echo "ERROR: $SDK_PATH is not a git checkout."
    echo "       Run: git -C \"$LOCAL_EDGE\" submodule update --init --recursive"
    exit 1
fi

current="$(git -C "$SDK_PATH" rev-parse HEAD)"
current_desc="$(git -C "$SDK_PATH" log -1 --date=short --format='%ad | %s')"

echo "Fetching upstream refs (read-only)..."
if ! git -C "$SDK_PATH" fetch --tags --quiet origin 2>/dev/null; then
    echo "WARNING: fetch failed -- no network, or the remote is unreachable."
    echo "         Reporting local state only; it may be out of date."
fi
echo

upstream_main="$(git -C "$SDK_PATH" rev-parse origin/main 2>/dev/null || echo '?')"
# Newest tag by version sort, not commit date -- Dobot's tags are the release
# signal, and v1.2.0 sorts after v1.0.9 only under -V.
newest_tag="$(git -C "$SDK_PATH" tag --list 'v*' 2>/dev/null | sort -V | tail -1)"
newest_tag_sha="$(git -C "$SDK_PATH" rev-parse "${newest_tag}^{commit}" 2>/dev/null || echo '?')"
current_tags="$(git -C "$SDK_PATH" tag --points-at HEAD 2>/dev/null | paste -sd, - )"

echo "  Vendored pin      ${current:0:12}  ${current_tags:+($current_tags)  }$current_desc"
echo "  Upstream main     ${upstream_main:0:12}"
echo "  Newest tag        ${newest_tag:-<none>}  (${newest_tag_sha:0:12})"
echo

behind="$(git -C "$SDK_PATH" rev-list --count HEAD..origin/main 2>/dev/null || echo '?')"

if [ "$current" = "$upstream_main" ] && [ "$current" = "$newest_tag_sha" ]; then
    echo "UP TO DATE -- vendored pin is both upstream main HEAD and the newest tag."
    exit 0
fi

if [ "$behind" = "0" ] || [ -z "$behind" ]; then
    echo "No new commits on origin/main."
else
    echo "BEHIND by $behind commit(s) on origin/main:"
    git -C "$SDK_PATH" log --oneline --no-decorate "HEAD..origin/main" 2>/dev/null | sed 's/^/    /'
fi

if [ "$newest_tag_sha" != "$current" ] && [ "$newest_tag_sha" != "?" ]; then
    echo
    echo "A newer tag exists: $newest_tag"
fi

# --- bundled DDS middleware -------------------------------------------------
# The version that matters most, and the one tags and commit subjects hide.
# dds_middleware_python compiles in Dobot's private dobotmh4 message
# definitions. When a release changes them, a device still running the old wheel
# stops receiving rt/lower/state from a robot on the new firmware -- and
# CycloneDDS refuses the match WITHOUT LOGGING ANYTHING, so it presents as a
# dead link rather than a version skew. Cameras keep working, which makes it
# worse. Read the version out of the wheel filename at each revision; that is
# the artifact you would actually install, so it cannot disagree with itself.
_wheel_version_at() {
    git -C "$SDK_PATH" ls-tree -r --name-only "$1" -- dist 2>/dev/null \
        | sed -nE 's#^dist/dds_middleware_python-([^-]+)-.*linux_aarch64\.whl$#\1#p' \
        | head -1
}

pinned_wheel="$(_wheel_version_at HEAD)"
upstream_wheel="$(_wheel_version_at origin/main)"
tag_wheel=""
[ "$newest_tag_sha" != "?" ] && tag_wheel="$(_wheel_version_at "$newest_tag_sha")"

echo
echo "  Bundled DDS middleware (dds_middleware_python):"
echo "      at our pin      ${pinned_wheel:-<none found>}"
echo "      upstream main   ${upstream_wheel:-<none found>}"
[ -n "$tag_wheel" ] && echo "      at $newest_tag       ${tag_wheel}"

if [ -n "$pinned_wheel" ] && [ -n "$upstream_wheel" ] &&    [ "$pinned_wheel" != "$upstream_wheel" ]; then
    cat <<WHEELEOF

  ⚠  THE DDS MIDDLEWARE VERSION CHANGED. Treat this as a wire-contract change,
     not a dependency bump:

       * Every edge device must be reinstalled -- the .deb and the wheel are a
         matched set, and update_edge.sh does NOT touch either.
       * A device on the old wheel talking to a robot on new firmware (or the
         reverse) silently receives nothing on rt/lower/state. No battery, no
         IMU, no motor state, no error anywhere.
       * So devices and robots must move together. Check what each device can
         actually see BEFORE and AFTER:
             scripts/check_device_sdk_runtime.sh
             EDGE_HOST=<other device> scripts/check_device_sdk_runtime.sh
WHEELEOF
fi

cat <<'EOF'

--------------------------------------------------------------------------
UPGRADE PROCEDURE (deliberate, reviewed -- do not automate)

An SDK bump can change robot behaviour, API surface, and the bundled DDS
middleware version. Read the changelog first:
    vendor/dobot_quad_sdk/docs/docs/changelog.md

 1. Read the changelog for every version between the current pin and the
    target. Note API removals/renames and any dds-middleware version change.

 2. Move the submodule to the target tag and record the new pin:
        git -C vendor/dobot_quad_sdk fetch --tags
        git -C vendor/dobot_quad_sdk checkout <new-tag>
        git add vendor/dobot_quad_sdk
        git commit -m "Bump vendored Dobot SDK to <new-tag>"

 3. Re-run the local test suites -- these catch API breakage without hardware:
        cd robot_bridge              && pytest
        cd ../sdk_playground         && pytest
        cd ../low_level_sdk_playground && pytest
        cd ../../shared              && pytest

 4. If dist/ shipped a new dds-middleware version, reinstall on EVERY edge
    device (the .deb and the Python wheel are a matched set -- a mismatch
    fails at import or, worse, silently at the wire level):
        sudo dpkg -i vendor/dobot_quad_sdk/dist/dds-middleware-with-thirdparty_*_arm64.deb
        pip install --force-reinstall \
            vendor/dobot_quad_sdk/dist/dds_middleware_python-*-linux_$(uname -m).whl
        python3 -c "import dds_middleware_python; print('ok')"

 5. Push, then sync the edge devices and confirm:
        git push
        scripts/check_edge_sync.sh

 6. Re-verify against real hardware before trusting it -- at minimum gRPC
    state read plus one DDS subscription:
        python3 -c "from dobot_quad import RobotClient; print(RobotClient('192.168.5.2:50051').get_current_state_name())"
        cd vendor/dobot_quad_sdk/low_level/python && python3 e4_imu_state_sub.py

 7. Update docs/07-tracker.md's per-example table if any E1-E9 behaviour
    changed, and note the bump in its "Last synced" entry.
--------------------------------------------------------------------------
EOF

exit 1
