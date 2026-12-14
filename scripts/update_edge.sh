#!/usr/bin/env bash
# Update one edge device to match this working copy, then verify it.
#
# RUN THIS ON YOUR DEV MACHINE, from the repo root. It SSHes *to* the device.
# Running it on the device makes it try to SSH to itself -- guarded below,
# because that mistake reports as a confusing "passwordless SSH failed".
#
#   roverhub-edge/scripts/update_edge.sh                                # Jetson (defaults)
#   EDGE_HOST=10.0.12.4 roverhub-edge/scripts/update_edge.sh           # Raspberry Pi
#   EDGE_HOST=10.0.12.4 DRY_RUN=1 roverhub-edge/scripts/update_edge.sh # show, don't touch
#
# Overridable: EDGE_USER, EDGE_HOST, EDGE_PATH, EDGE_SHARED_PATH, EDGE_VENV,
#              LOCAL_SHARED, DRY_RUN, SKIP_TESTS, DEVICE_TESTS, LOCAL_PYTHON.
#
# Tests (2026-12-13): the full suite runs HERE, before the device is touched
# (step 1b, ~11 min). The device gets a quick check (step 6): every module
# imported with its own interpreter, plus the tests that touch its installed
# packages. DEVICE_TESTS=full runs the whole suite on the device as well
# (35 min on the Jetson, and it loads the live device). SKIP_TESTS=1 skips both.
#
# Companion to check_edge_sync.sh, which only *reports* drift. This one closes
# it. Read that script's header for what "in sync" means.
#
# Why this exists rather than a documented checklist: the checklist has four
# steps that are each easy to skip, and skipping any of them fails silently.
# Every guard below corresponds to a real incident:
#
#   * Unpushed local commits. The device pulls from GitHub, not from your disk.
#     A deploy that "worked" while the fix sat unpushed cost a debugging session:
#     the device was verified running old code while the fix was three commits
#     deep in a local branch.
#   * The two repos are independent. `shared/` was extracted into
#     github.com/dgholmes/roverhub-shared, so it has its own commit/push cycle.
#     Pushing roverhub-edge alone silently leaves the wire contract behind.
#   * shared/ is provisioned differently per device. The Jetson predates the
#     extraction and has an scp'd copy with no git; the Pi is a real clone.
#     Auto-detected below, because guessing wrong is a no-op that looks fine.
#   * Stale __pycache__. A .pyc from a deleted/renamed module keeps resolving
#     after the source is gone, so a device can run code that no longer exists
#     in any repo.
#   * Bridge restart. main.py reads config and constructs everything at startup,
#     so a running bridge keeps executing the old code no matter what you pull.
#     Deliberately NOT automated: restarting drops control of a physical robot,
#     which is the operator's call, not a script's.

set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-~/roverhub/roverhub-edge}"
EDGE_SHARED_PATH="${EDGE_SHARED_PATH:-~/roverhub/shared}"
EDGE_VENV="${EDGE_VENV:-~/roverhub/roverhub-edge/robot_bridge/.venv}"
DRY_RUN="${DRY_RUN:-}"
SKIP_TESTS="${SKIP_TESTS:-}"
DEVICE_TESTS="${DEVICE_TESTS:-quick}"
# The tests that touch the device's installed packages: the SDK adapter and
# its gRPC stubs, the DDS readers, numpy's stair detection.
DEVICE_QUICK_TESTS="tests/test_dobot_adapter.py tests/test_low_level_reader.py tests/test_stair_detector.py tests/test_stair_camera.py"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_EDGE="$(cd "$SCRIPT_DIR/.." && pwd)"
LOCAL_SHARED="${LOCAL_SHARED:-$(cd "$LOCAL_EDGE/../shared" 2>/dev/null && pwd)}"

FAILED=0
DID_CHANGE=0

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-8s %-24s %s\n' "$1" "$2" "${3:-}"; }
_run() {
    if [ -n "$DRY_RUN" ]; then
        printf '  DRY-RUN  would run: %s\n' "$*"
        return 0
    fi
    "$@"
}

echo
echo "Updating ${EDGE_USER}@${EDGE_HOST} to match $(basename "$LOCAL_EDGE") + $(basename "${LOCAL_SHARED:-shared}")"
[ -n "$DRY_RUN" ] && echo "DRY_RUN set -- nothing will be modified."
echo

# --- 0: reachability --------------------------------------------------------
if ! _ssh true 2>/dev/null; then
    echo "ERROR: passwordless SSH to ${EDGE_USER}@${EDGE_HOST} failed."
    echo "       See docs/guides/07-edge-ssh-and-sync.md section 1."
    exit 1
fi
_say OK "ssh" "reachable"

# --- 0b: are we accidentally running ON the target device? -------------------
# If EDGE_HOST resolves back to this machine, every step below would "update the
# device" by ssh-ing to itself: pulls appear to work, the deploy looks green, and
# nothing has moved between machines. Comparing hostnames catches it portably --
# no dependency on `ip`, which the Windows dev machine doesn't have.
remote_host_name="$(_ssh 'hostname' 2>/dev/null | tr -d ' \r')"
local_host_name="$(hostname 2>/dev/null | tr -d ' \r')"
if [ -n "$remote_host_name" ] && [ "$remote_host_name" = "$local_host_name" ]; then
    echo
    echo "ERROR: EDGE_HOST=${EDGE_HOST} is THIS machine (hostname '${local_host_name}')."
    echo
    echo "       Run this on your DEV machine, from the repo root -- it copies code"
    echo "       *to* a device over SSH. Run on the device it just talks to itself,"
    echo "       which looks like a successful deploy while nothing has moved."
    echo
    echo "       On the dev machine:  roverhub-edge/scripts/update_edge.sh"
    exit 1
fi

# --- 1: local repos must be committed AND pushed ----------------------------
# The device pulls from GitHub. Anything not pushed cannot reach it, and a
# device that reports "in sync" against an unpushed HEAD is lying to you.
_check_local_repo() {
    local path="$1" label="$2"
    # -e, not -d: in a git worktree .git is a file pointing at the main repo.
    [ -e "$path/.git" ] || { _say SKIP "$label" "not a git repo at $path"; return; }

    local dirty unpushed upstream
    dirty="$(git -C "$path" status --porcelain --untracked-files=no | wc -l | tr -d ' ')"
    if [ "$dirty" != "0" ]; then
        _say WARN "$label" "$dirty tracked file(s) uncommitted -- they will NOT reach the device"
    fi

    if ! upstream="$(git -C "$path" rev-parse --abbrev-ref '@{u}' 2>/dev/null)"; then
        _say WARN "$label" "no upstream branch; cannot verify it is pushed"
        return
    fi
    unpushed="$(git -C "$path" log --oneline "@{u}..HEAD" 2>/dev/null | wc -l | tr -d ' ')"
    if [ "$unpushed" != "0" ]; then
        _say FAIL "$label" "$unpushed commit(s) not pushed to $upstream"
        echo "             Run: git -C \"$path\" push"
        FAILED=1
    else
        _say OK "$label" "committed and pushed ($upstream)"
    fi
}
_check_local_repo "$LOCAL_EDGE" "roverhub-edge"
[ -n "$LOCAL_SHARED" ] && _check_local_repo "$LOCAL_SHARED" "shared"

if [ "$FAILED" != "0" ]; then
    echo
    echo "Refusing to deploy: the device pulls from GitHub, so unpushed work cannot reach it."
    exit 1
fi

# --- 1b: the full suite, here, before the device is touched ----------------
# Here rather than on the device: ~11 min on a dev machine against 35 min on
# the Jetson, where it also shares the CPU with the live bridge and Nav2.
# Step 6 still proves the code loads on the device's own packages.
if [ -n "$SKIP_TESTS" ] || [ -n "$DRY_RUN" ]; then
    _say SKIP "tests (here)" "skipped"
else
    local_py="${LOCAL_PYTHON:-}"
    if [ -z "$local_py" ]; then
        for c in "$LOCAL_EDGE/robot_bridge/.venv/Scripts/python.exe" "$LOCAL_EDGE/robot_bridge/.venv/bin/python"; do
            [ -x "$c" ] && { local_py="$c"; break; }
        done
    fi
    if [ -z "$local_py" ]; then
        _say FAIL "tests (here)" "no robot_bridge/.venv here; set LOCAL_PYTHON, or SKIP_TESTS=1 to deploy untested"
        exit 1
    fi
    echo "  ...      tests (here)             full suite, about 11 min"
    local_out="$(cd "$LOCAL_EDGE/robot_bridge" && "$local_py" -X utf8 -m pytest -q -p no:cacheprovider 2>&1 | tail -15)"
    if printf '%s' "$local_out" | grep -qE "[0-9]+ passed" && ! printf '%s' "$local_out" | grep -qE "[0-9]+ (failed|error)"; then
        _say OK "tests (here)" "$(printf '%s' "$local_out" | grep -oE '[0-9]+ passed.*' | tail -1)"
    else
        _say FAIL "tests (here)" "the device was not touched"
        printf '%s\n' "$local_out" | sed 's/^/             /'
        exit 1
    fi
fi

# --- 2: refuse to clobber edge-side edits -----------------------------------
# Tracked files modified directly on the device exist nowhere else. A --ff-only
# pull would fail anyway; failing here says why.
edge_dirty="$(_ssh "cd $EDGE_PATH && git status --porcelain --untracked-files=no | wc -l" 2>/dev/null | tr -d ' \r')"
if [ "${edge_dirty:-0}" != "0" ]; then
    _say FAIL "device edits" "$edge_dirty tracked file(s) modified on the device"
    _ssh "cd $EDGE_PATH && git status --short --untracked-files=no" 2>/dev/null | sed 's/^/             /'
    echo
    echo "Those changes exist only on that device. Either save them, or discard with:"
    echo "  ssh ${EDGE_USER}@${EDGE_HOST} 'cd $EDGE_PATH && git checkout -- <paths>'"
    exit 1
fi
_say OK "device edits" "none"

# --- 3: pull roverhub-edge (+ SDK submodule) --------------------------------
edge_before="$(_ssh "cd $EDGE_PATH && git rev-parse --short HEAD" 2>/dev/null | tr -d ' \r')"
if ! _run _ssh "cd $EDGE_PATH && git pull --ff-only --quiet && git submodule update --init --recursive --quiet"; then
    _say FAIL "roverhub-edge" "pull failed"
    echo "             If it asked for a username, the remote is HTTPS on a private repo."
    echo "             Switch it to SSH:"
    echo "               ssh ${EDGE_USER}@${EDGE_HOST} 'cd $EDGE_PATH && \\"
    echo "                 git remote set-url origin git@github.com:dgholmes/roverhub-edge.git'"
    exit 1
fi
edge_after="$(_ssh "cd $EDGE_PATH && git rev-parse --short HEAD" 2>/dev/null | tr -d ' \r')"
if [ "$edge_before" != "$edge_after" ]; then
    _say OK "roverhub-edge" "$edge_before -> $edge_after"
    DID_CHANGE=1
else
    _say OK "roverhub-edge" "already at $edge_after"
fi

# --- 4: shared/ -- git clone or scp'd copy ----------------------------------
# Auto-detected: the Pi is a clone of roverhub-shared, the Jetson predates that
# extraction and carries an scp'd copy with no git. Guessing wrong is a silent
# no-op, which is why this asks the device rather than assuming.
if _ssh "cd $EDGE_SHARED_PATH && git rev-parse --show-toplevel >/dev/null 2>&1"; then
    shared_before="$(_ssh "cd $EDGE_SHARED_PATH && git rev-parse --short HEAD" | tr -d ' \r')"
    if _run _ssh "cd $EDGE_SHARED_PATH && git pull --ff-only --quiet"; then
        shared_after="$(_ssh "cd $EDGE_SHARED_PATH && git rev-parse --short HEAD" | tr -d ' \r')"
        [ "$shared_before" != "$shared_after" ] && DID_CHANGE=1
        _say OK "shared (git)" "$shared_before -> $shared_after"
    else
        _say FAIL "shared (git)" "pull failed"
        FAILED=1
    fi
elif [ -n "$LOCAL_SHARED" ] && [ -d "$LOCAL_SHARED/schemas" ]; then
    # scp-provisioned. Copy only the Python sources the bridge imports; never
    # .git or __pycache__.
    if _run scp -q -o BatchMode=yes "$LOCAL_SHARED"/*.py \
            "${EDGE_USER}@${EDGE_HOST}:${EDGE_SHARED_PATH}/" \
       && _run scp -q -o BatchMode=yes "$LOCAL_SHARED"/schemas/*.py \
            "${EDGE_USER}@${EDGE_HOST}:${EDGE_SHARED_PATH}/schemas/"; then
        _say OK "shared (scp)" "copied *.py + schemas/*.py"
        DID_CHANGE=1
    else
        _say FAIL "shared (scp)" "copy failed"
        FAILED=1
    fi
    echo "             This device predates the roverhub-shared extraction. Consider"
    echo "             reprovisioning it as a clone -- see guide 08 section 8."
else
    _say SKIP "shared" "no git repo on device and no local shared/ found"
fi

# --- 5: stale bytecode ------------------------------------------------------
# A .pyc outlives its source. After a rename or delete the old module keeps
# importing, so the device runs code that exists in no repo.
_run _ssh "find ~/roverhub -name __pycache__ -type d -not -path '*/.venv/*' -exec rm -rf {} + 2>/dev/null; true"
_say OK "bytecode" "__pycache__ cleared"

# --- 5b: SDK gRPC stubs -----------------------------------------------------
# The vendored SDK ships grpc_service.proto but not the Python generated from it
# (its setup.py runs protoc at install). Bumping the submodule updates the proto
# and robot_client.py while leaving the old generated code in place, so new SDK
# methods fail at call time: the v1.3.0 bump left both devices without SetLeds
# until 2026-10-22. Regenerated every run -- it takes a second and is idempotent.
# $HOME, not ~: EDGE_PATH defaults to "~/..." and the remote shell only expands a
# tilde at the start of a word, so `-I~/roverhub/...` reached protoc literally.
proto_dir="${EDGE_PATH/#\~/\$HOME}/vendor/dobot_quad_sdk/high_level/python/dobot_quad/proto"
if _run _ssh "$EDGE_VENV/bin/python -m grpc_tools.protoc -I$proto_dir --python_out=$proto_dir \
        --grpc_python_out=$proto_dir $proto_dir/grpc_service.proto \
    && sed -i 's/^import grpc_service_pb2 as grpc__service__pb2/from . import grpc_service_pb2 as grpc__service__pb2/' \
        $proto_dir/grpc_service_pb2_grpc.py"; then
    _say OK "sdk grpc stubs" "regenerated from grpc_service.proto"
else
    _say FAIL "sdk grpc stubs" "protoc failed -- is grpcio-tools in $EDGE_VENV?"
    exit 1
fi

# --- 6: prove it imports and passes on the device ---------------------------
# Run on the device too: this is the only check that exercises the device's
# own interpreter, venv and installed wheels. Quick by default (step 1b ran
# the full suite here): every module imported, plus the tests that touch
# those packages. DEVICE_TESTS=full for the whole suite.
if [ -n "$SKIP_TESTS" ] || [ -n "$DRY_RUN" ]; then
    _say SKIP "tests" "skipped"
else
    if [ "$DEVICE_TESTS" = "full" ]; then
        device_tests=""
    else
        imp_out="$(_ssh "cd $EDGE_PATH/robot_bridge && $EDGE_VENV/bin/python tools/import_check.py 2>&1")"
        if [ $? -eq 0 ]; then
            _say OK "imports" "$(printf '%s' "$imp_out" | head -1)"
        else
            _say FAIL "imports" "see output below"
            printf '%s\n' "$imp_out" | sed 's/^/             /'
            FAILED=1
        fi
        device_tests="$DEVICE_QUICK_TESTS"
    fi
    test_out="$(_ssh "cd $EDGE_PATH/robot_bridge && $EDGE_VENV/bin/python -m pytest -q -p no:cacheprovider $device_tests 2>&1 | tail -3")"
    if printf '%s' "$test_out" | grep -qE "[0-9]+ passed" && ! printf '%s' "$test_out" | grep -qE "failed|error"; then
        _say OK "tests" "$(printf '%s' "$test_out" | grep -oE '[0-9]+ passed.*' | head -1)"
    else
        _say FAIL "tests" "see output below"
        printf '%s\n' "$test_out" | sed 's/^/             /'
        FAILED=1
    fi
fi

# --- 7: is a bridge running on the old code? --------------------------------
# Never restarted automatically: that drops control of a physical robot.
# Matched by working directory as well as command line: perception
# (perception/.venv/bin/python main.py) has the same command line shape, and
# must never be reported -- or killed -- as the bridge.
running="$(_ssh 'for p in $(pgrep -f "[p]ython main.py"); do \
    case "$(readlink /proc/$p/cwd)" in */robot_bridge) echo "$p";; esac; done | head -1' | tr -d ' \r')"
echo
if [ -n "$running" ]; then
    if [ -n "$DRY_RUN" ]; then
        # No pull ran, so before==after always. Can't infer anything.
        echo "A bridge is running (PID ${running}). DRY_RUN cannot tell whether it"
        echo "would need restarting -- re-run without DRY_RUN to find out."
    elif [ "$DID_CHANGE" != "0" ]; then
        echo "⚠  A bridge is running (PID ${running}) and is STILL EXECUTING THE OLD CODE."
    else
        echo "A bridge is running (PID ${running}); nothing changed, so no restart needed."
    fi
    echo
    echo "   main.py reads config and builds everything at startup, so a restart is"
    echo "   required. Not done here -- it drops control of the robot. Restart it"
    echo "   yourself, from a shell with the DDS env sourced if low-level is enabled:"
    echo
    echo "     ssh ${EDGE_USER}@${EDGE_HOST}"
    echo "     kill ${running}"
    echo "     cd ~/roverhub/roverhub-edge && source scripts/setup_dds_env.sh"
    echo "     cd robot_bridge && python main.py"
    echo
    echo "   CYCLONEDDS_URI is NOT read from .env -- a bridge started without it"
    echo "   runs cleanly and receives no DDS data at all."
else
    echo "No bridge running. Start it with:"
    echo "     ssh ${EDGE_USER}@${EDGE_HOST}"
    echo "     cd ~/roverhub/roverhub-edge && source scripts/setup_dds_env.sh"
    echo "     cd robot_bridge && python main.py"
fi

# --- 7b: perception, if installed -------------------------------------------
# Restarting perception is harmless (it owns no robot state), but systemctl
# needs sudo, which wants a password on the Jetson -- so print, don't run.
# Never installs it: that is scripts/install_perception.sh.
#
# Before the restart hint, two checks that would have caught 2026-11-11..18,
# when a deploy added engine markers to a device that had none, nothing said
# so, and perception stayed down a week after its next restart:
#   * would it start? `main.py --check-engines` runs the service's own marker
#     check with the device's own venv. Read-only: builds nothing. Through
#     start_perception.sh, as the unit starts it: on a device with connection
#     modes perception/.env no longer holds CLOUD_MQTT_URL, the mode file does.
#   * is it running? A failed unit is named, with its last error line.
if _ssh "systemctl list-unit-files roverhub-perception.service 2>/dev/null | grep -q roverhub-perception"; then
    echo
    p_check="$(_ssh "cd $EDGE_PATH/perception && ./start_perception.sh --check-engines 2>/dev/null; echo \"exit=\$?\"" | tr -d '\r')"
    p_code="$(printf '%s\n' "$p_check" | sed -n 's/^exit=//p' | tail -1)"
    p_line="$(printf '%s\n' "$p_check" | grep -v '^exit=' | tail -1)"
    case "$p_code" in
        0)  _say OK "perception engines" "${p_line:-ready}" ;;
        78) _say FAIL "perception engines" "${p_line} -- it will refuse to start (exit 78)"
            FAILED=1 ;;
        *)  _say WARN "perception engines" "could not check (exit ${p_code:-?}${p_line:+: $p_line})" ;;
    esac
    p_state="$(_ssh 'systemctl is-active roverhub-perception 2>/dev/null' | tr -d ' \r')"
    case "$p_state" in
        active) _say OK "perception service" "running" ;;
        failed) _say FAIL "perception service" "FAILED -- $(_ssh 'journalctl -u roverhub-perception -n 200 --no-pager -o cat 2>/dev/null | grep -E "ERROR|Error" | tail -1' | tr -d '\r' | cut -c1-140)"
                FAILED=1 ;;
        *)      _say WARN "perception service" "${p_state:-unknown} (stopped by hand?)" ;;
    esac
    if [ "$p_code" = 78 ]; then
        echo "     Write the markers once, robot parked (guide 14 section 2.2; seconds when the"
        echo "     engines are already cached, 7-9 minutes when they must be built):"
        echo "     ssh -t ${EDGE_USER}@${EDGE_HOST} \"sudo systemctl stop roverhub-perception; cd ~/roverhub/roverhub-edge/perception && .venv/bin/python main.py --build-engines && sudo systemctl restart roverhub-perception\""
    elif [ "$p_state" = failed ]; then
        echo "     Read why: ssh ${EDGE_USER}@${EDGE_HOST} journalctl -u roverhub-perception -n 50"
    elif [ -z "$DRY_RUN" ] && [ "$DID_CHANGE" != "0" ]; then
        echo "Perception is installed and the code changed; restart it to pick that up:"
        echo "     ssh ${EDGE_USER}@${EDGE_HOST} sudo systemctl restart roverhub-perception"
    else
        echo "Perception is installed; nothing changed, so no restart needed."
    fi
fi

# --- 8: independent verification -------------------------------------------
if [ -z "$DRY_RUN" ] && [ -x "$SCRIPT_DIR/check_edge_sync.sh" ]; then
    echo
    echo "--- check_edge_sync.sh ---"
    EDGE_USER="$EDGE_USER" EDGE_HOST="$EDGE_HOST" EDGE_PATH="$EDGE_PATH" \
        EDGE_SHARED_PATH="$EDGE_SHARED_PATH" "$SCRIPT_DIR/check_edge_sync.sh" || FAILED=1
fi

echo
[ "$FAILED" = "0" ] && echo "Update complete." || echo "Update finished WITH FAILURES -- see above."
exit "$FAILED"
