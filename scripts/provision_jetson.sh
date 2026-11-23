#!/usr/bin/env bash
# Provision a new Jetson as a RoverHub edge device, in one go (guide 18).
#
#   EDGE_HOST=10.0.12.x roverhub-edge/scripts/provision_jetson.sh
#   EDGE_HOST=10.0.12.x DRY_RUN=1 roverhub-edge/scripts/provision_jetson.sh   # report only
#
# RUN ON YOUR DEV MACHINE, from Git Bash, like the other install scripts. The
# Jetson must already be flashed (JetPack 6.2.2), set up with user rover, on
# WiFi, and take this machine's SSH key (guide 18 sections 3-5). Then:
#
#   1. checks the device is reachable and is a Jetson on L4T R36;
#   2. GitHub access FROM the device: makes it a key if it has none, and stops
#      with the key to add if GitHub does not know it yet;
#   3. clones roverhub-edge (+ the SDK submodule) and roverhub-shared into
#      ~/roverhub on the device, on the branches checked out here -- the same
#      ones as rover-jetson when this machine is on them;
#   4. runs scripts/provision_jetson_device.sh ON the device over `ssh -t`:
#      apt, JetPack components, ROS 2, Livox, FAST-LIO2, nav_ws, the bridge
#      venv and SDK wheel, WiFi, power mode, network profiles, boot order.
#      sudo asks for rover's password there, once;
#   5. stops if robot_bridge/.env still has CHANGE_ME values -- fill them in
#      and re-run (perception copies its ids and key from that file);
#   6. reuses the dev-machine installers: install_go2rtc.sh,
#      install_perception.sh (models from this machine, or from rover-jetson
#      when this machine has none), install_nav_service.sh (no map needed:
#      the nav unit waits for one from the console's Use this map) and
#      install_service.sh. They stage their units and stop at sudo;
#   7. installs and starts the staged units in one `ssh -t` (password again),
#      and offers the reboot the WiFi driver and power mode need;
#   8. verifies: update_edge.sh (stubs, the bridge tests on the device,
#      check_edge_sync.sh), check_wifi_power.sh, install_nav_service.sh
#      --verify, then preflight.sh with this device as the Jetson.
#
# Safe to re-run at any point: every step skips what is done. It never edits
# a .env that exists, never restarts a running service, never reboots unasked.
# Exit: 0 all done; 2 done, with steps left for a person (listed); 1 failed.
#
# Overridable: EDGE_USER (rover), EDGE_HOST (required), MODELS_FROM
#   (rover@10.0.12.116: where to copy the perception models from when this
#   machine has none; read-only there), DRY_RUN, plus provision_jetson_device.sh's
#   LIDAR_IP and LIDAR_IFACE, passed through.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-}"
MODELS_FROM="${MODELS_FROM:-rover@10.0.12.116}"
DRY_RUN="${DRY_RUN:-}"
REMOTE_EDGE="/home/${EDGE_USER}/roverhub/roverhub-edge"
REMOTE_SHARED="/home/${EDGE_USER}/roverhub/shared"
ROVER_JETSON="10.0.12.116"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_EDGE="$(cd "$SCRIPT_DIR/.." && pwd)"
LOCAL_SHARED="$(cd "$LOCAL_EDGE/../shared" 2>/dev/null && pwd)"

TODOS=() UNITS=() FAILED=0

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
# Interactive: sudo on the device asks for the password on this terminal.
_ssh_tty() { ssh -t -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-6s %-22s %s\n' "$1" "$2" "${3:-}"; }
todo() { _say TODO "$1" "$2"; TODOS+=("$1: $2"); }
phase() { printf '\n######## %s\n' "$1"; }

finish() {
    echo
    echo "================ provision_jetson.sh: ${EDGE_USER}@${EDGE_HOST} ================"
    if [ ${#TODOS[@]} -gt 0 ]; then
        echo "Left for a person:"
        printf '  - %s\n' "${TODOS[@]}"
        echo "Re-run this script after any of them; finished steps are skipped."
    else
        echo "Nothing left for a person."
    fi
    echo "=========================================================================="
    [ "$FAILED" = 1 ] && exit 1
    [ ${#TODOS[@]} -gt 0 ] && exit 2
    exit 0
}

if [ -z "$EDGE_HOST" ]; then
    echo "Set EDGE_HOST to the new Jetson's address:  EDGE_HOST=10.0.12.x $0" >&2
    exit 2
fi
if [ "$EDGE_HOST" = "$ROVER_JETSON" ] && [ -z "${ALLOW_EXISTING:-}" ]; then
    echo "EDGE_HOST=$EDGE_HOST is rover-jetson, the working device. This script is for" >&2
    echo "new ones; re-provisioning a live robot's bridge is not what you want. To check" >&2
    echo "it read-only instead:  ssh ${EDGE_USER}@$EDGE_HOST '$REMOTE_EDGE/scripts/provision_jetson_device.sh --check'" >&2
    exit 2
fi

echo
echo "Provisioning ${EDGE_USER}@${EDGE_HOST} as a RoverHub edge device$( [ -n "$DRY_RUN" ] && echo ' (DRY_RUN: report only)')"

# --- 1: the device ------------------------------------------------------------
phase "1. the device"
if ! _ssh true 2>/dev/null; then
    _say FAIL ssh "no passwordless SSH to ${EDGE_USER}@${EDGE_HOST}"
    echo
    echo "Install this machine's key on it first (PowerShell, asks rover's password once):"
    echo "  type \$env:USERPROFILE\\.ssh\\id_ed25519.pub | ssh ${EDGE_USER}@${EDGE_HOST} \"mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys\""
    echo "Guide 07 section 1.2."
    exit 1
fi
_say OK ssh "reachable, key auth"
facts="$(_ssh 'uname -m; head -1 /etc/nv_tegra_release 2>/dev/null; hostname; python3 --version 2>&1' | tr -d '\r')"
arch="$(sed -n 1p <<<"$facts")" rel="$(sed -n 2p <<<"$facts")" host_name="$(sed -n 3p <<<"$facts")"
[ "$arch" = aarch64 ] || { _say FAIL arch "$arch -- not a Jetson"; exit 1; }
case "$rel" in
    *"R36 (release), REVISION: 5.0"*) _say OK l4t "R36.5.0 (JetPack 6.2.2), hostname $host_name" ;;
    *"R36 (release)"*) _say WARN l4t "${rel#\# } -- rover-jetson is R36.5.0" ;;
    *) _say FAIL l4t "not L4T R36: ${rel:-unknown}. Flash JetPack 6.2.2 first (guide 18 section 3)"; exit 1 ;;
esac
[ "$host_name" = ubuntu ] && todo hostname "still 'ubuntu' (as rover-jetson): give it its own, sudo hostnamectl set-hostname <name> (guide 18 section 4)"

# --- 2: GitHub from the device ------------------------------------------------
phase "2. GitHub access from the device"
gh="$(_ssh 'ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=10 -T git@github.com 2>&1' | tr -d '\r')"
case "$gh" in
    *"successfully authenticated"*) _say OK github "${gh%%!*}!" ;;
    *)
        if [ -z "$DRY_RUN" ]; then
            _ssh 'test -f ~/.ssh/id_ed25519 || ssh-keygen -q -t ed25519 -N "" -C "rover@$(hostname)" -f ~/.ssh/id_ed25519'
        fi
        _say STOP github "the device cannot read the private repos yet"
        echo
        echo "Add this key at https://github.com/settings/keys (account-wide: one key"
        echo "covers roverhub-edge and roverhub-shared; a deploy key would need one per repo):"
        echo
        _ssh 'cat ~/.ssh/id_ed25519.pub 2>/dev/null' | tr -d '\r' | sed 's/^/  /'
        echo
        echo "Then re-run this script. (Guide 07 section 1.5.)"
        exit 2 ;;
esac

# --- 3: clones ----------------------------------------------------------------
phase "3. code on the device"
edge_branch="$(git -C "$LOCAL_EDGE" branch --show-current)"
shared_branch="$( [ -n "$LOCAL_SHARED" ] && git -C "$LOCAL_SHARED" branch --show-current)"
for pair in "roverhub-edge:$LOCAL_EDGE:$edge_branch" "shared:$LOCAL_SHARED:$shared_branch"; do
    IFS=: read -r name path br <<<"$pair"
    [ -n "$path" ] && [ -n "$br" ] || continue
    if git -C "$path" ls-remote --exit-code --heads origin "$br" >/dev/null 2>&1; then
        ahead="$(git -C "$path" rev-list --count "origin/$br..HEAD" 2>/dev/null || echo '?')"
        [ "$ahead" = 0 ] && _say OK "$name" "branch $br, pushed" \
            || _say WARN "$name" "branch $br has $ahead commit(s) not pushed -- the device clones from GitHub and will not have them"
    else
        _say FAIL "$name" "branch $br is not on GitHub -- push it first; the device clones from there"
        exit 1
    fi
done
if _ssh "test -d $REMOTE_EDGE/.git"; then
    _say OK roverhub-edge "$(_ssh "cd $REMOTE_EDGE && git rev-parse --abbrev-ref HEAD && git rev-parse --short HEAD" | tr -d '\r' | paste -sd@) (update_edge.sh pulls it, step 8)"
elif [ -n "$DRY_RUN" ]; then
    _say WOULD roverhub-edge "git clone -b $edge_branch into $REMOTE_EDGE"
else
    _ssh "mkdir -p ~/roverhub && git clone -q -b $edge_branch git@github.com:dgholmes/roverhub-edge.git $REMOTE_EDGE \
          && cd $REMOTE_EDGE && git submodule update --init --recursive --quiet" \
        || { _say FAIL roverhub-edge "clone failed"; exit 1; }
    _say DONE roverhub-edge "cloned $edge_branch with the SDK submodule"
fi
if _ssh "test -d $REMOTE_SHARED/.git"; then
    _say OK shared "$(_ssh "cd $REMOTE_SHARED && git rev-parse --abbrev-ref HEAD && git rev-parse --short HEAD" | tr -d '\r' | paste -sd@)"
elif [ -n "$DRY_RUN" ]; then
    _say WOULD shared "git clone -b ${shared_branch:-master} into $REMOTE_SHARED"
else
    _ssh "git clone -q ${shared_branch:+-b $shared_branch} git@github.com:dgholmes/roverhub-shared.git $REMOTE_SHARED" \
        || { _say FAIL shared "clone failed"; exit 1; }
    _say DONE shared "cloned ${shared_branch:-default branch}"
fi

# --- 4: the on-device half ------------------------------------------------------
phase "4. on the device: scripts/provision_jetson_device.sh"
dev_env="${LIDAR_IP:+LIDAR_IP=$LIDAR_IP }${LIDAR_IFACE:+LIDAR_IFACE=$LIDAR_IFACE }"
if [ -n "$DRY_RUN" ]; then
    if _ssh "test -f $REMOTE_EDGE/scripts/provision_jetson_device.sh"; then
        _ssh "${dev_env}bash $REMOTE_EDGE/scripts/provision_jetson_device.sh --check"
    else
        _say WOULD device "run provision_jetson_device.sh (not on the device yet)"
    fi
    echo
    echo "DRY_RUN: stopping before anything that installs."
    finish
fi
_ssh "test -f $REMOTE_EDGE/scripts/provision_jetson_device.sh" || {
    _say FAIL device "no scripts/provision_jetson_device.sh on the device's $edge_branch -- commit and push it first"
    exit 1
}
echo "It asks for rover's sudo password once. Builds take a while (FAST-LIO2 alone"
echo "several minutes); if the connection drops, re-run this script -- it resumes."
_ssh_tty "${dev_env}bash $REMOTE_EDGE/scripts/provision_jetson_device.sh"
rc=$?
case $rc in
    0) _say OK device "nothing left" ;;
    2) todo device "provision_jetson_device.sh listed steps for a person (its summary, above)" ;;
    *) _say FAIL device "provision_jetson_device.sh failed (exit $rc) -- see above, fix, re-run"; FAILED=1; finish ;;
esac

# --- 5: robot_bridge/.env -------------------------------------------------------
phase "5. robot_bridge/.env"
unfilled="$(_ssh "sed -n 's/^\([A-Z_][A-Z0-9_]*\)=.*CHANGE_ME.*/\1/p' $REMOTE_EDGE/robot_bridge/.env 2>/dev/null" | tr -d '\r' | tr '\n' ' ')"
if [ -n "$unfilled" ]; then
    todo .env "fill in ${unfilled}in $REMOTE_EDGE/robot_bridge/.env"
    echo
    echo "The services are not installed until this robot's ids are in .env: perception"
    echo "copies them, and a bridge with the wrong ROBOT_ID talks to the cloud as"
    echo "another robot. Edit it on the device, then re-run this script:"
    echo
    echo "  ssh -t ${EDGE_USER}@${EDGE_HOST} nano $REMOTE_EDGE/robot_bridge/.env"
    finish
fi
_say OK .env "no CHANGE_ME left"

# --- 6: the dev-machine installers --------------------------------------------
phase "6. services: the existing install scripts"
# Each stages its unit and stops at sudo (exit 2) on a device whose sudo
# wants a password; the units are installed together in step 7.
run_installer() {   # LABEL UNIT SCRIPT [ARGS...]
    local label="$1" unit="$2"; shift 2
    echo
    echo "--- $label: $1"
    EDGE_USER="$EDGE_USER" EDGE_HOST="$EDGE_HOST" bash "$@"
    local r=$?
    case $r in
        0) _say OK "$label" "installed" ;;
        2) _say OK "$label" "prepared; $unit is installed in step 7 (the sudo lines above are run for you there)"
           UNITS+=("$unit") ;;
        *) return $r ;;
    esac
    return 0
}

run_installer go2rtc roverhub-go2rtc.service "$SCRIPT_DIR/install_go2rtc.sh" \
    || todo go2rtc "install_go2rtc.sh failed -- read above, re-run"

models_dir="$LOCAL_EDGE/perception/models"
models=(dfine_s.onnx vitpose_plus_s.onnx face_detection_yunet_2023mar.onnx)
missing_models=()
for m in "${models[@]}"; do [ -f "$models_dir/$m" ] || missing_models+=("$m"); done
if [ ${#missing_models[@]} -gt 0 ] && [ -n "$MODELS_FROM" ]; then
    # Read-only on the source device: scp copies FROM it. perception/models/
    # is gitignored, so this only fills this machine's copy.
    mkdir -p "$models_dir"
    for m in "${missing_models[@]}"; do
        scp -q -o BatchMode=yes "$MODELS_FROM:roverhub/roverhub-edge/perception/models/$m" "$models_dir/$m" \
            && _say DONE model "$m copied here from $MODELS_FROM" \
            || _say WARN model "$m: could not copy from $MODELS_FROM"
    done
fi
if run_installer perception roverhub-perception.service "$SCRIPT_DIR/install_perception.sh"; then :; else
    todo perception "install_perception.sh failed (models? onnxruntime index?) -- read above, re-run"
fi

if run_installer nav roverhub-nav.service "$SCRIPT_DIR/install_nav_service.sh"; then :; else
    todo nav "nav service not installed: install_nav_service.sh failed -- read above (a map named in ~/.config/roverhub/nav.env that is not on the device? guide 18 section 7), then re-run"
fi

run_installer bridge roverhub-bridge.service "$SCRIPT_DIR/install_service.sh" \
    || todo bridge "install_service.sh failed -- read above, re-run"

# --- 7: install the units, in one sudo session ------------------------------------
phase "7. systemd units"
if [ ${#UNITS[@]} -gt 0 ]; then
    echo "Installing ${UNITS[*]} from deploy/ (sudo password again):"
    _ssh_tty "bash $REMOTE_EDGE/scripts/provision_jetson_device.sh --units ${UNITS[*]}"
    case $? in
        0) _say OK units "${UNITS[*]}" ;;
        2) todo units "see the --units summary above" ;;
        *) _say FAIL units "--units failed"; FAILED=1 ;;
    esac
else
    _say OK units "nothing staged"
    if _ssh "test -s ~/.local/state/roverhub/provision/reboot-needed"; then
        todo reboot "the device needs a reboot (WiFi driver / power mode): ssh -t ${EDGE_USER}@${EDGE_HOST} sudo reboot"
    fi
fi

# --- 8: verify ------------------------------------------------------------------
phase "8. verify"
if ! _ssh true 2>/dev/null; then
    todo verify "the device is rebooting: when it is back, re-run this script to verify (it skips what is done)"
    finish
fi
echo "--- update_edge.sh (stubs, the bridge's tests on the device, check_edge_sync.sh)"
EDGE_USER="$EDGE_USER" EDGE_HOST="$EDGE_HOST" bash "$SCRIPT_DIR/update_edge.sh" \
    || todo verify "update_edge.sh reported failures (above)"
echo
echo "--- check_wifi_power.sh"
EDGE_USER="$EDGE_USER" EDGE_HOST="$EDGE_HOST" bash "$SCRIPT_DIR/check_wifi_power.sh" \
    || todo wifi "check_wifi_power.sh not clean -- after a reboot it should be; if not, guide 06 section 4 step 4"
if _ssh "systemctl list-unit-files roverhub-nav.service | grep -q roverhub-nav"; then
    echo
    echo "--- install_nav_service.sh --verify"
    EDGE_USER="$EDGE_USER" EDGE_HOST="$EDGE_HOST" bash "$SCRIPT_DIR/install_nav_service.sh" --verify \
        || todo nav "nav unit not up yet -- install_nav_service.sh --verify again in 30 s"
fi
echo
echo "--- preflight.sh with this device as the Jetson (also checks the Pi and the robots)"
EDGE_HOST_01="$EDGE_HOST" bash "$SCRIPT_DIR/preflight.sh" \
    || todo preflight "preflight.sh not clean -- with the robot cabled and on, read its list (above)"

finish
