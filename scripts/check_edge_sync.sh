#!/usr/bin/env bash
#
# Verify the edge device is running the same code as this dev machine.
#
#   roverhub-edge/scripts/check_edge_sync.sh              # report only
#   roverhub-edge/scripts/check_edge_sync.sh --fix        # offer to pull/sync
#
# Compares, between this machine and the edge device:
#   1. roverhub-edge git HEAD              (the bridge code itself)
#   2. vendor/dobot_quad_sdk submodule pin  (the SDK version)
#   3. dirty/uncommitted state on both ends
#   4. shared/schemas/ content hash         (the wire contract; see below for
#                                            why a hash and not just git)
#
# Why #4 is checked by content hash rather than git state: `shared/` lives in the
# ROOT repo, not roverhub-edge, so this script's HEAD comparison (#1) says nothing
# about it. Devices provisioned before 2026-08-05 -- when the root repo gained a
# remote -- have an scp'd copy that no `git pull` will ever update, and the Jetson
# is one of them. A schema change made here and not re-copied produces wire-format
# mismatches between bridge and cloud that look like data bugs, not deployment
# bugs. Hashing the files catches that regardless of how the device got them, and
# also catches a shared/ edited directly on the device.
#
# Overridable: EDGE_HOST, EDGE_USER, EDGE_PATH, SHARED_PATH.
# Requires passwordless SSH to the edge device -- see
# docs/guides/07-edge-ssh-and-sync.md if `ssh <user>@<host>` still prompts.

set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-~/roverhub/roverhub-edge}"
EDGE_SHARED_PATH="${EDGE_SHARED_PATH:-~/roverhub/shared}"
# The device venv whose interpreter is asked where shared.schemas resolves.
EDGE_VENV_PY="${EDGE_VENV_PY:-$EDGE_PATH/robot_bridge/.venv/bin/python}"

# Resolve local paths relative to this script, so it works from any cwd.
_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_EDGE="$(cd "$_script_dir/.." && pwd)"
SHARED_PATH="${SHARED_PATH:-$(cd "$LOCAL_EDGE/../shared" 2>/dev/null && pwd)}"

FIX=0
[ "${1:-}" = "--fix" ] && FIX=1

# Pick a working local Python. Don't just use `python3`: on Windows it commonly
# resolves to the Microsoft Store stub in WindowsApps, which is on PATH but
# fails when executed -- so `which python3` succeeds while running it does not.
# Probe by actually running each candidate. (The edge device is Linux, where
# python3 is correct, so this only affects the local side.)
PY_LOCAL=""
for _cand in python3 python py; do
    if command -v "$_cand" >/dev/null 2>&1 && "$_cand" -c 'pass' >/dev/null 2>&1; then
        PY_LOCAL="$_cand"
        break
    fi
done

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }

drift=0
_report() {  # name  local  remote
    if [ "$2" = "$3" ]; then
        printf '  OK       %-24s %s\n' "$1" "$2"
    else
        drift=1
        printf '  DRIFT    %-24s\n' "$1"
        printf '             local:  %s\n' "$2"
        printf '             edge:   %s\n' "$3"
    fi
}

echo "Comparing this machine against ${EDGE_USER}@${EDGE_HOST}:${EDGE_PATH}"
echo

if ! _ssh true 2>/dev/null; then
    echo "ERROR: passwordless SSH to ${EDGE_USER}@${EDGE_HOST} failed."
    echo "       Set up key auth first -- see docs/guides/07-edge-ssh-and-sync.md."
    exit 1
fi

# --- 1/2/3: git state on both ends -------------------------------------------
local_head="$(git -C "$LOCAL_EDGE" rev-parse HEAD 2>/dev/null || echo '?')"
local_sub="$(git -C "$LOCAL_EDGE" submodule status vendor/dobot_quad_sdk 2>/dev/null | awk '{print $1}' | tr -d '+-' || echo '?')"
local_dirty="$(git -C "$LOCAL_EDGE" status --porcelain 2>/dev/null | grep -v '^?? ' | wc -l | tr -d ' ')"

remote_head="$(_ssh "git -C $EDGE_PATH rev-parse HEAD 2>/dev/null || echo '?'")"
remote_sub="$(_ssh "git -C $EDGE_PATH submodule status vendor/dobot_quad_sdk 2>/dev/null | awk '{print \$1}' | tr -d '+-' || echo '?'")"
remote_dirty="$(_ssh "git -C $EDGE_PATH status --porcelain 2>/dev/null | grep -v '^?? ' | wc -l | tr -d ' '")"

_report "roverhub-edge HEAD"  "$local_head" "$remote_head"
_report "SDK submodule pin"   "$local_sub"  "$remote_sub"

# Uncommitted edits are treated asymmetrically, deliberately:
#
#   Local edits  -> WARN. Normal mid-development state. It only means you have
#                   work not yet deployed, not that the edge is running the wrong
#                   thing. Flagging this as drift would make the script report
#                   "OUT OF SYNC" during virtually every working session, which
#                   trains people to ignore it.
#   Edge edits   -> DRIFT, and the more serious kind. Files edited directly on
#                   the device exist nowhere else: they're absent from git, from
#                   this machine, and from any backup, and the next `git pull`
#                   on the device may overwrite or conflict with them.
if [ "$remote_dirty" != "0" ] && [ "$remote_dirty" != "?" ]; then
    drift=1
    printf '  DRIFT    %-24s %s\n' "edge-side edits" "$remote_dirty tracked file(s) modified ON THE DEVICE"
    printf '             These exist only on the edge -- not in git, not here.\n'
    printf '             Inspect before pulling:  ssh %s@%s "git -C %s diff"\n' \
        "$EDGE_USER" "$EDGE_HOST" "$EDGE_PATH"
else
    printf '  OK       %-24s %s\n' "edge-side edits" "none (device matches its commit)"
fi

if [ "$local_dirty" != "0" ] && [ "$local_dirty" != "?" ]; then
    printf '  WARN     %-24s %s\n' "local uncommitted" "$local_dirty tracked file(s) not yet committed/pushed"
    printf '             Normal during development -- but the edge cannot receive\n'
    printf '             these until they are committed and pushed.\n'
fi

# --- 4: shared/schemas/ content hash ----------------------------------------
# Delegated to scripts/schema_hash.py rather than done inline in shell. Doing it
# with `sha256sum | sort | sha256sum` looks simpler but is NOT portable: Git Bash
# on Windows defaults to binary mode and emits "<hash> *./file" while Linux emits
# "<hash>  ./file", and both the asterisk and the whitespace difference change the
# re-hashed text and the sort order -- yielding a false "DRIFT" between an
# identical Windows checkout and Linux edge device. Normalising that inside a
# shell pipeline nested through `ssh` + `eval` was brittle enough that the Python
# helper is the simpler answer. See that file's docstring.
# Ask the interpreter where shared.schemas actually resolves, rather than assuming
# a path. That is the only approach that works across all the ways it can be
# installed, and they are all in play:
#   editable from a sibling clone -> /home/rover/roverhub/shared/schemas
#   pip install from a git URL    -> .../site-packages/shared/schemas
#   scp'd copy (older devices)    -> /home/rover/roverhub/shared/schemas
# Hardcoding the path silently reported "missing" for the pip case and would
# break again on any future layout change. Falls back to SHARED_PATH if the
# import fails (e.g. the venv isn't set up yet).
_locate='import shared.schemas, os; print(os.path.dirname(shared.schemas.__file__))'

if [ -z "$PY_LOCAL" ]; then
    echo "  SKIP     shared/schemas/          (no working local python found)"
else
    local_dir="$("$PY_LOCAL" -c "$_locate" 2>/dev/null || echo '')"
    [ -z "$local_dir" ] && [ -n "${SHARED_PATH:-}" ] && local_dir="$SHARED_PATH/schemas"

    remote_dir="$(_ssh "$EDGE_VENV_PY -c '$_locate'" 2>/dev/null || echo '')"
    [ -z "$remote_dir" ] && remote_dir="$EDGE_SHARED_PATH/schemas"

    if [ -z "$local_dir" ] || [ ! -d "$local_dir" ]; then
        echo "  SKIP     shared/schemas/          (cannot locate locally; is shared/ installed?)"
    else
        local_shared="$("$PY_LOCAL" "$_script_dir/schema_hash.py" "$local_dir" 2>/dev/null || echo 'error')"
        # Ship the hasher to the edge each run so the two sides can never disagree
        # about which version of the algorithm they used.
        if scp -q -O -o BatchMode=yes "$_script_dir/schema_hash.py" \
                "${EDGE_USER}@${EDGE_HOST}:/tmp/rh_schema_hash.py" 2>/dev/null; then
            remote_shared="$(_ssh "python3 /tmp/rh_schema_hash.py '$remote_dir'" 2>/dev/null || echo 'error')"
        else
            remote_shared="scp-failed"
        fi
        _report "shared/schemas/ hash" "$local_shared" "$remote_shared"
        # Surface the resolved locations when they differ in kind, since
        # "editable here, pip-installed there" is worth knowing even when the
        # contents match.
        case "$local_dir$remote_dir" in
            *site-packages*) printf '             local:  %s\n             edge:   %s\n' "$local_dir" "$remote_dir" ;;
        esac
    fi
fi

echo
if [ "$drift" = "0" ]; then
    echo "In sync."
    exit 0
fi

echo "OUT OF SYNC. To reconcile:"
echo
echo "  # 1. Commit and push any local bridge changes first:"
echo "  git -C \"$LOCAL_EDGE\" push"
echo
echo "  # 2. Update the edge device:"
echo "  ssh ${EDGE_USER}@${EDGE_HOST} 'git -C $EDGE_PATH pull && git -C $EDGE_PATH submodule update --init --recursive'"
echo
echo "  # 3. Update shared/ -- which command depends on how this device was provisioned."
echo "  #    Cloned (root repo has a remote as of 2026-08-05):"
echo "  ssh ${EDGE_USER}@${EDGE_HOST} 'git -C \$(dirname $EDGE_SHARED_PATH) pull'"
echo "  #    Or scp'd (devices provisioned before that, incl. the Jetson):"
echo "  scp -O -r \"$SHARED_PATH\" ${EDGE_USER}@${EDGE_HOST}:$EDGE_SHARED_PATH"
echo
echo "  # 4. If the SDK submodule pin changed, reinstall its artifacts on the edge:"
echo "  #    see docs/guides/03-vendor-low-level-examples-testing-guide.md section 1"
echo
echo "  # 5. Restart the bridge so it picks up the new code."

if [ "$FIX" = "1" ]; then
    echo
    read -r -p "Run steps 2 and 3 now? [y/N] " ans
    case "$ans" in
        [yY]*)
            _ssh "git -C $EDGE_PATH pull && git -C $EDGE_PATH submodule update --init --recursive" || exit 1
            [ -n "${SHARED_PATH:-}" ] && scp -O -r "$SHARED_PATH" "${EDGE_USER}@${EDGE_HOST}:$EDGE_SHARED_PATH"
            echo "Done. Re-run without --fix to confirm, then restart the bridge."
            ;;
        *) echo "Skipped." ;;
    esac
fi

exit 1
