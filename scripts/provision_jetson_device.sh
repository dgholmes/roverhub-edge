#!/usr/bin/env bash
# The on-device half of provisioning a new Jetson (guide 18): takes a freshly
# flashed Jetson Orin Nano Super (JetPack 6.2.2 / L4T R36.5, user rover) to
# the state rover-jetson runs in, for everything that has to happen ON the
# device and needs sudo.
#
#   scripts/provision_jetson_device.sh              # do it; asks for the sudo password once
#   scripts/provision_jetson_device.sh --check      # report only: no sudo, changes nothing
#   scripts/provision_jetson_device.sh --units roverhub-bridge.service ...
#                                                   # install + enable units from deploy/
#
# RUN ON THE NEW JETSON, as rover, from its clone at ~/roverhub/roverhub-edge.
# The dev machine's scripts/provision_jetson.sh clones the repos and runs this
# for you over `ssh -t`; running it by hand on the device does the same.
#
# What it does, in order (each step skips what is already done, so a re-run
# after a failure or a dropped SSH session picks up where it stopped):
#    1. checks the device: aarch64, L4T R36.5, Python 3.10, user rover;
#    2. power mode MAXN_SUPER (nvpmodel mode 2 on JetPack 6.2.2, what rover-jetson runs);
#    3. WiFi power saving off at both layers (deploy/rtl8822ce.conf; guide 06 4.4);
#    4. JetPack's CUDA/TensorRT/OpenCV if SDK Manager did not install them,
#       then the apt packages rover-jetson has (never lets apt REMOVE one);
#    5. ROS 2 Humble + the extras of guides 10/11/12/15, rosdep;
#    6. GitHub access, the shared/ clone, the SDK submodule;
#    7. Dobot's DDS middleware .deb at the SDK pin, and the socket-buffer sysctl;
#    8. NetworkManager profiles: roverhub-robot-link (192.168.5.10/24) and
#       roverhub-lidar-link (192.168.1.5/24), and the CycloneDDS config;
#    9. the bridge venv: requirements, the SDK, shared/, the pinned
#       dds_middleware_python wheel, cyclonedds for /joy (install_joy_publisher.sh);
#   10. Livox-SDK2, livox_ros_driver2 and FAST-LIO2 at rover-jetson's commits;
#   11. nav_ws (guide 15 section 2);
#   12. robot_bridge/.env from deploy/bridge.env.jetson.example, if absent;
#   13. the firmware boot order: new devices added at the bottom
#       (NewDeviceHierarchy 00) and the drive first (guide 11 section 3.1).
# It ends with what it did and what is left for a person. It does NOT install
# the systemd units (that is --units, run by provision_jetson.sh after the
# dev-machine install scripts), never restarts a running service, and never
# reboots without asking.
#
# Exit: 0 done, nothing left; 2 done, but something is left for a person
# (listed); 1 a step failed (fix it and re-run).
#
# Overridable: NVP_MODE_NAME (MAXN_SUPER) or NVP_MODE (an id), ROBOT_LINK_ADDR (192.168.5.10/24),
#   LIDAR_LINK_ADDR (192.168.1.5/24), LIDAR_IP (the lidar's own address; found
#   by a sweep when the lidar is plugged in), LIDAR_IFACE, SHARED_BRANCH,
#   ROS_APT_SOURCE_VERSION (latest; 1.3.0 if GitHub's API does not answer).
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
# PROVISION_EDGE: the repo, when the script is piped in (bash -s -- --check)
# rather than run from it -- how it is checked read-only against rover-jetson.
EDGE="${PROVISION_EDGE:-$(cd "$SCRIPT_DIR/.." && pwd)}"
EXPECTED_EDGE="/home/rover/roverhub/roverhub-edge"   # the units hardcode it
SHARED="${SHARED_PATH:-$HOME/roverhub/shared}"
BRIDGE="$EDGE/robot_bridge"
VPY="$BRIDGE/.venv/bin/python"
SDK="$EDGE/vendor/dobot_quad_sdk"
LIVOX_SDK2_DIR="$HOME/Livox-SDK2"
LIVOX_WS="$HOME/livox_ws"
NAV_WS="$HOME/roverhub/nav_ws"
STATE_DIR="${XDG_STATE_HOME:-$HOME/.local/state}/roverhub/provision"
REBOOT_FILE="$STATE_DIR/reboot-needed"

# Power mode by NAME; its id is read from /etc/nvpmodel.conf (2 on JetPack
# 6.2.2). MAXN_SUPER since 2026-11-19: at 25W the CPU could not keep up and the
# WiFi stalled (guide 06 section 5). NVP_MODE (an id) overrides the name.
NVP_MODE_NAME="${NVP_MODE_NAME:-MAXN_SUPER}"
NVP_MODE="${NVP_MODE:-$(sed -n "s/^< POWER_MODEL ID=\([0-9]*\) NAME=$NVP_MODE_NAME >.*/\1/p" /etc/nvpmodel.conf 2>/dev/null | head -1)}"
ROBOT_LINK_ADDR="${ROBOT_LINK_ADDR:-192.168.5.10/24}"
LIDAR_LINK_ADDR="${LIDAR_LINK_ADDR:-192.168.1.5/24}" # the lidar ARPs for .5 (guide 11 section 3)
LIDAR_IP="${LIDAR_IP:-}"
LIDAR_IFACE="${LIDAR_IFACE:-}"
RMEM_MAX=16777216                                    # setup_dds_env.sh's ceiling

# What rover-jetson built, read off it 2026-11-19 (guide 18 section 2).
LIVOX_SDK2_REV="c0796f04c143143899c87a773d9f6b7136453c0b"     # v1.3.1-3
LIVOX_DRIVER_REV="21445540f0d100dc86a7e6df312dd70bbdb4afdf"   # 1.2.6-2
FAST_LIO_REV="a4743b095409588842a5b30ddfa27e29d2f99164"       # branch ROS2
# ...plus scripts/patches/fast_lio_imu_queue.py (IMU queue 10 -> 4000, no whole-map copy each
# second): without it every survey longer than ~10 min slid along corridors (2026-11-20).
FAST_LIO_BUILD="$FAST_LIO_REV+imuq1"

# rover-jetson's manually installed packages that RoverHub uses (apt-mark
# showmanual, 2026-11-19), minus what JetPack or ROS pull in themselves.
APT_BASE=(
    git curl wget rsync nano build-essential cmake pkg-config
    python3-pip python3.10-venv python3-numpy python3-scipy python3-opencv
    software-properties-common gnupg lsb-release locales
    iw net-tools nmap tcpdump iputils-arping mosquitto-clients efibootmgr
    libboost-dev libyaml-cpp-dev cyclonedds-dev libpcl-dev libeigen3-dev
    ffmpeg gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good
    gstreamer1.0-plugins-bad nvidia-l4t-gstreamer
)
ROS_PKGS=(
    ros-humble-desktop ros-humble-rmw-cyclonedds-cpp
    ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pcl-ros
    ros-humble-rtabmap-ros ros-humble-camera-calibration
    ros-humble-image-transport-plugins ros-humble-tf2-tools
    ros-humble-tf-transformations ros-humble-rosbag2-storage-mcap
    ros-humble-foxglove-bridge
    python3-colcon-common-extensions python3-rosdep python3-vcstool
)
# JetPack's own: present when SDK Manager's "Jetson SDK Components" ran.
JETPACK_PKGS=(cuda-toolkit-12-6 libcudnn9-cuda-12 tensorrt libopencv-dev vpi3-dev)

CHECK=0
DID=() TODOS=() WOULDS=() WARNS=()
APT_UPDATED=0
KEEPALIVE_PID=""

_say() { printf '  %-6s %-22s %s\n' "$1" "$2" "${3:-}"; }
ok()   { _say OK "$1" "${2:-}"; }
did()  { _say DONE "$1" "${2:-}"; DID+=("$1: ${2:-}"); }
todo() { _say TODO "$1" "${2:-}"; TODOS+=("$1: ${2:-}"); }
warn() { _say WARN "$1" "${2:-}"; WARNS+=("$1: ${2:-}"); }
step() { printf '\n== %s\n' "$1"; }
# need LABEL WHAT -- true when this run should act; in --check it records
# what would be done and returns false.
need() {
    if [ "$CHECK" = 1 ]; then
        _say WOULD "$1" "$2"
        WOULDS+=("$1: $2")
        return 1
    fi
    return 0
}

summary() {
    echo
    echo "================ provision_jetson_device.sh: summary ================"
    if [ ${#DID[@]} -gt 0 ]; then
        echo "Done this run:"
        printf '  - %s\n' "${DID[@]}"
    else
        echo "Done this run: nothing -- everything was already in place."
    fi
    if [ ${#WOULDS[@]} -gt 0 ]; then
        echo "Would do (--check, nothing changed):"
        printf '  - %s\n' "${WOULDS[@]}"
    fi
    if [ ${#WARNS[@]} -gt 0 ]; then
        echo "Warnings:"
        printf '  - %s\n' "${WARNS[@]}"
    fi
    if [ -s "$REBOOT_FILE" ]; then
        echo "Reboot needed (lie the robot down first) for:"
        sed -n 's/^reason=/  - /p' "$REBOOT_FILE"
    fi
    if [ ${#TODOS[@]} -gt 0 ]; then
        echo "Left for a person:"
        printf '  - %s\n' "${TODOS[@]}"
    fi
    echo "======================================================================"
}

die() {
    _say FAIL "$1" "${2:-}"
    summary
    echo "Stopped at a failed step. Fix it and re-run; finished steps are skipped."
    exit 1
}

reboot_needed() {
    [ "$CHECK" = 1 ] && return 0
    mkdir -p "$STATE_DIR"
    if [ ! -s "$REBOOT_FILE" ]; then
        echo "boot_id=$(cat /proc/sys/kernel/random/boot_id)" >"$REBOOT_FILE"
    fi
    grep -qxF "reason=$1" "$REBOOT_FILE" || echo "reason=$1" >>"$REBOOT_FILE"
}

# A reboot since the marker was written clears it.
clear_stale_reboot_marker() {
    [ "$CHECK" = 1 ] && return 0
    [ -f "$REBOOT_FILE" ] || return 0
    local was
    was="$(sed -n 's/^boot_id=//p' "$REBOOT_FILE")"
    if [ "$was" != "$(cat /proc/sys/kernel/random/boot_id)" ]; then
        rm -f "$REBOOT_FILE"
    fi
}

start_sudo() {
    [ "$CHECK" = 1 ] && return 0
    echo
    echo "sudo is needed for apt, dpkg, NetworkManager, nvpmodel and /etc. Type"
    echo "rover's password once; it is kept alive for the rest of the run."
    sudo -v || die sudo "no sudo -- is rover in the sudo group?"
    # Builds and apt take far longer than sudo's 15-minute timestamp.
    ( while kill -0 "$$" 2>/dev/null; do sudo -n -v 2>/dev/null; sleep 50; done ) &
    KEEPALIVE_PID=$!
    trap '[ -n "$KEEPALIVE_PID" ] && kill "$KEEPALIVE_PID" 2>/dev/null' EXIT
}

pkg_installed() {
    dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q "install ok installed"
}

apt_update_once() {
    [ "$APT_UPDATED" = 1 ] && return 0
    sudo apt-get update -q || die apt "apt-get update failed -- is the network up?"
    APT_UPDATED=1
}

# apt_install LABEL PKG... -- installs the missing ones. Refuses if apt would
# remove anything to make room: that is how ros-humble-desktop takes
# JetPack's OpenCV (guide 10 section 3.1).
apt_install() {
    local label="$1"; shift
    local missing=() p removals
    for p in "$@"; do pkg_installed "$p" || missing+=("$p"); done
    if [ ${#missing[@]} -eq 0 ]; then
        ok "$label" "all $# present"
        return 0
    fi
    need "$label" "apt-get install ${missing[*]}" || return 0
    apt_update_once
    removals="$(apt-get -s install -y "${missing[@]}" 2>/dev/null | sed -n 's/^Remv \([^ ]*\).*/\1/p')"
    if [ -n "$removals" ]; then
        die "$label" "apt would REMOVE: $(echo $removals) -- stopped. Guide 10 section 3.1"
    fi
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -q "${missing[@]}" \
        || die "$label" "apt-get install failed (re-run to see apt's output)"
    did "$label" "installed ${missing[*]}"
}

# Run in a subshell with ROS (and optionally more workspaces) sourced.
# setup.bash reads unset variables, so never under set -u.
with_ros() {
    ( set +u
      # shellcheck disable=SC1091
      source /opt/ros/humble/setup.bash
      "$@" )
}

stamp_get() { cat "$STATE_DIR/$1" 2>/dev/null; }
# built_at STAMP REPO REV -- was REV built? The stamp says so; a workspace
# built by hand before this script existed (rover-jetson) has no stamp, and
# counts as built when its checkout is at REV.
built_at() {
    local s
    s="$(stamp_get "$1")"
    [ "$s" = "$3" ] || { [ -z "$s" ] && [ "$(git -C "$2" rev-parse HEAD 2>/dev/null)" = "$3" ]; }
}
stamp_set() { mkdir -p "$STATE_DIR" && printf '%s\n' "$2" >"$STATE_DIR/$1"; }

# --------------------------------------------------------------------------
# --units: install + enable systemd units from deploy/ (after the dev-machine
# install scripts have prepared what each one needs).
# --------------------------------------------------------------------------
do_units() {
    local u changed_running=()
    [ $# -gt 0 ] || die units "name at least one unit, e.g. roverhub-bridge.service"
    for u in "$@"; do
        [ -f "$EDGE/deploy/$u" ] || die units "no $EDGE/deploy/$u"
    done
    step "systemd units: $*"
    clear_stale_reboot_marker
    start_sudo
    for u in "$@"; do
        if cmp -s "$EDGE/deploy/$u" "/etc/systemd/system/$u"; then
            ok "$u" "unit file up to date"
        else
            sudo install -m 644 "$EDGE/deploy/$u" "/etc/systemd/system/$u" || die "$u" "install failed"
            did "$u" "installed /etc/systemd/system/$u"
            systemctl is-active --quiet "$u" && changed_running+=("$u")
        fi
    done
    sudo systemctl daemon-reload || die units "daemon-reload failed"
    local pids=()
    for u in "$@"; do
        if [ "$(systemctl is-enabled "$u" 2>/dev/null)" = enabled ]; then
            ok "$u" "enabled at boot"
        else
            sudo systemctl enable "$u" >/dev/null 2>&1 || die "$u" "enable failed"
            did "$u" "enabled at boot"
        fi
        if systemctl is-active --quiet "$u"; then
            ok "$u" "running"
        else
            # A failed start is reported, not fatal: the bridge without a robot,
            # for one, keeps retrying by design (guide 06 section 9).
            # In the background, all at once: the bridge's start waits for its
            # READY (up to 90 s). Never a bare `wait` -- the sudo keep-alive
            # loop is a background job too, and lives until this script exits.
            sudo systemctl start "$u" >/dev/null 2>&1 &
            pids+=($!)
        fi
    done
    [ ${#pids[@]} -gt 0 ] && wait "${pids[@]}"
    sleep 5
    for u in "$@"; do
        local st
        st="$(systemctl is-active "$u" 2>/dev/null)"
        case "$st" in
            active) ok "$u" "active" ;;
            activating) warn "$u" "still starting -- systemctl status $u" ;;
            *) todo "$u" "$st -- read why: journalctl -u $u -n 40 --no-pager" ;;
        esac
    done
    for u in "${changed_running[@]}"; do
        todo "$u" "unit file changed while it ran; it runs the old one until: sudo systemctl restart $u"
    done
    summary
    if [ -s "$REBOOT_FILE" ] && [ -t 0 ]; then
        echo
        read -r -p "Reboot now to apply the above? Lie the robot down first. [y/N] " ans
        case "$ans" in
            y|Y|yes|YES) sudo systemctl reboot; exit 0 ;;
        esac
        echo "Not rebooting. Reboot later with: sudo reboot"
    fi
    [ ${#TODOS[@]} -eq 0 ] && exit 0 || exit 2
}

# --------------------------------------------------------------------------
case "${1:-}" in
    --check) CHECK=1 ;;
    --units) shift; MODE=units ;;
    "") ;;
    -h|--help) sed -n '2,45p' "$0"; exit 0 ;;
    *) echo "usage: $0 [--check | --units UNIT...]" >&2; exit 2 ;;
esac

echo
echo "Provisioning $(hostname) as a RoverHub edge device$( [ "$CHECK" = 1 ] && echo ' (--check: nothing will change)')"

# --- 1: is this the device the rest assumes? --------------------------------
step "1. device"
[ "$(id -u)" != 0 ] || die user "run as rover, not root (sudo is asked for when needed)"
[ "$(id -un)" = rover ] || die user "user is $(id -un); the units run as rover from /home/rover"
[ "$EDGE" = "$EXPECTED_EDGE" ] || die repo "this clone is at $EDGE; the units expect $EXPECTED_EDGE"
ok user "rover, repo at $EDGE"
[ "$(uname -m)" = aarch64 ] || die arch "$(uname -m), not aarch64"
rel="$(head -1 /etc/nv_tegra_release 2>/dev/null)"
case "$rel" in
    *"R36 (release), REVISION: 5.0"*) ok l4t "R36.5.0 (JetPack 6.2.2), as rover-jetson" ;;
    *"R36 (release)"*) warn l4t "${rel#\# } -- rover-jetson is R36.5.0; continuing" ;;
    *) die l4t "not L4T R36 (JetPack 6): ${rel:-no /etc/nv_tegra_release}. Reflash, guide 18 section 3" ;;
esac
pyv="$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null)"
[ "$pyv" = 3.10 ] || die python "python3 is ${pyv:-missing}; the DDS wheel is cp310"
ok python "3.10"
if [ "${MODE:-}" = units ]; then
    do_units "$@"
fi
curl -sfI --max-time 15 https://github.com >/dev/null || die network "github.com unreachable -- is WiFi up?"
ok network "github.com reachable"
clear_stale_reboot_marker
[ "$CHECK" = 1 ] || mkdir -p "$STATE_DIR"
start_sudo

# --- 2: power mode ----------------------------------------------------------
step "2. power mode"
cur_mode="$(nvpmodel -q 2>/dev/null | tail -n 1 | tr -d ' \r')"
mode_name="$(sed -n "s/^< POWER_MODEL ID=$NVP_MODE NAME=\([^ ]*\) >.*/\1/p" /etc/nvpmodel.conf 2>/dev/null)"
if [ -z "$NVP_MODE" ]; then
    warn nvpmodel "no $NVP_MODE_NAME in /etc/nvpmodel.conf -- power mode left as it is (mode ${cur_mode:-?})"
elif [ "$cur_mode" = "$NVP_MODE" ]; then
    ok nvpmodel "mode $NVP_MODE (${mode_name:-?})"
elif need nvpmodel "mode ${cur_mode:-?} -> $NVP_MODE (${mode_name:-?})"; then
    # nvpmodel may ask whether to reboot now; the answer is no, we ask at the end.
    printf 'no\n' | sudo nvpmodel -m "$NVP_MODE" >/dev/null 2>&1
    did nvpmodel "set mode $NVP_MODE (${mode_name:-?}); applies fully after a reboot"
    reboot_needed "power mode $NVP_MODE"
fi

# --- 3: WiFi power saving, both layers (guide 06 section 4 step 4) ----------
step "3. WiFi power saving"
wifi_if="$(nmcli -t -f DEVICE,TYPE device status 2>/dev/null | awk -F: '$2=="wifi"{print $1; exit}')"
if [ -z "$wifi_if" ]; then
    warn wifi "no WiFi interface found"
else
    module="$(basename "$(readlink -f "/sys/class/net/$wifi_if/device/driver/module" 2>/dev/null)")"
    if [ "$module" = rtl8822ce ]; then
        want="$(grep -m1 '^options rtl8822ce ' "$EDGE/deploy/rtl8822ce.conf")"
        have="$(grep -m1 '^options rtl8822ce ' /etc/modprobe.d/rtl8822ce.conf 2>/dev/null)"
        if [ "$have" = "$want" ]; then
            ok driver "/etc/modprobe.d/rtl8822ce.conf as in deploy/"
        elif [ -n "$have" ]; then
            warn driver "/etc/modprobe.d/rtl8822ce.conf differs from deploy/ (another country code?) -- kept"
        elif need driver "copy deploy/rtl8822ce.conf to /etc/modprobe.d/"; then
            sudo install -m 644 "$EDGE/deploy/rtl8822ce.conf" /etc/modprobe.d/rtl8822ce.conf \
                || die driver "could not write /etc/modprobe.d/rtl8822ce.conf"
            did driver "/etc/modprobe.d/rtl8822ce.conf (driver power saving off from the next boot)"
        fi
        if [ "$(cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt 2>/dev/null)" != 0 ]; then
            reboot_needed "WiFi driver power saving (rtl8822ce options load at boot)"
        fi
    else
        warn driver "WiFi module is ${module:-unknown}, not rtl8822ce: only the NetworkManager layer applies"
    fi
    wifi_prof="$(nmcli -t -f NAME,DEVICE con show --active 2>/dev/null | awk -F: -v d="$wifi_if" '$2==d{print $1; exit}')"
    if [ -n "$wifi_prof" ]; then
        ps="$(nmcli -g 802-11-wireless.powersave con show "$wifi_prof" 2>/dev/null)"
        if [ "$ps" = disable ] || [ "$ps" = 2 ]; then
            ok networkmanager "\"$wifi_prof\" powersave off"
        elif need networkmanager "\"$wifi_prof\" powersave -> 2 (off)"; then
            sudo nmcli con modify "$wifi_prof" 802-11-wireless.powersave 2 \
                || die networkmanager "could not modify \"$wifi_prof\""
            # Now as well, without re-activating the link this session may be on.
            sudo iw dev "$wifi_if" set power_save off 2>/dev/null
            did networkmanager "\"$wifi_prof\" powersave off (and iw power_save off now)"
        fi
    else
        warn networkmanager "no active WiFi profile on $wifi_if -- set powersave 2 once it has one"
    fi
fi

# --- 4: JetPack components, then apt packages -------------------------------
step "4. JetPack components and apt packages"
jp_missing=()
for p in "${JETPACK_PKGS[@]}"; do pkg_installed "$p" || jp_missing+=("$p"); done
if [ ${#jp_missing[@]} -eq 0 ]; then
    ok jetpack "CUDA 12.6, cuDNN 9, TensorRT 10.3, OpenCV, VPI present"
elif need jetpack "apt-get install nvidia-jetpack (missing: ${jp_missing[*]})"; then
    # SDK Manager's "Jetson SDK Components" installs these one by one; the
    # meta-package is the same set from NVIDIA's r36.5 apt repo. Before ROS:
    # ros-humble-desktop must find JetPack's OpenCV already there.
    apt_update_once
    sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -q nvidia-jetpack \
        || die jetpack "apt-get install nvidia-jetpack failed"
    did jetpack "installed nvidia-jetpack (was missing: ${jp_missing[*]})"
fi
case "$(dpkg-query -W -f='${Version}' libopencv-dev 2>/dev/null)" in
    4.8*) ok opencv "JetPack's libopencv-dev 4.8" ;;
    "") [ "$CHECK" = 1 ] || warn opencv "libopencv-dev not installed" ;;
    *) warn opencv "libopencv-dev is $(dpkg-query -W -f='${Version}' libopencv-dev), not JetPack's 4.8 (ROS was installed before JetPack?)" ;;
esac
apt_install apt "${APT_BASE[@]}"
if ! locale -a 2>/dev/null | grep -ix 'en_US.utf8' >/dev/null; then
    if need locale "generate en_US.UTF-8 (ROS 2 needs a UTF-8 locale)"; then
        sudo locale-gen en_US.UTF-8 >/dev/null && sudo update-locale LANG=en_US.UTF-8 \
            && did locale "en_US.UTF-8" || die locale "locale-gen failed"
    fi
else
    ok locale "en_US.UTF-8 available"
fi

# --- 5: ROS 2 Humble (guide 10) ---------------------------------------------
step "5. ROS 2 Humble"
if pkg_installed ros2-apt-source || ls /etc/apt/sources.list.d/ros2* >/dev/null 2>&1; then
    ok "ros apt source" "present"
elif need "ros apt source" "add packages.ros.org via ros2-apt-source"; then
    sudo add-apt-repository -y universe >/dev/null || die "ros apt source" "add-apt-repository universe failed"
    v="${ROS_APT_SOURCE_VERSION:-$(curl -s --max-time 15 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')}"
    v="${v:-1.3.0}"
    deb="/tmp/ros2-apt-source_${v}.deb"
    curl -fsSL -o "$deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${v}/ros2-apt-source_${v}.$(. /etc/os-release && echo "$VERSION_CODENAME")_all.deb" \
        || die "ros apt source" "download of ros2-apt-source $v failed (guide 10 section 5.2 has the fallback)"
    sudo apt-get install -y -q "$deb" >/dev/null || die "ros apt source" "install of $deb failed"
    APT_UPDATED=0
    did "ros apt source" "ros2-apt-source $v"
fi
apt_install ros "${ROS_PKGS[@]}"
if [ -f /opt/ros/humble/setup.bash ]; then
    if [ -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
        ok rosdep "initialised"
    elif need rosdep "rosdep init"; then
        sudo rosdep init >/dev/null && did rosdep "rosdep init" || warn rosdep "rosdep init failed"
    fi
    if [ -d "$HOME/.ros/rosdep/sources.cache" ]; then
        ok "rosdep update" "cache present"
    elif need "rosdep update" "rosdep update (as rover)"; then
        rosdep update >/dev/null 2>&1 && did "rosdep update" "done" || warn "rosdep update" "failed -- run it by hand later; nothing here needs it"
    fi
    with_ros ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1 \
        && ok ros "humble with rmw_cyclonedds_cpp" \
        || { [ "$CHECK" = 1 ] || die ros "rmw_cyclonedds_cpp not found after install"; }
fi

# --- 6: code: GitHub, shared/, the SDK submodule ----------------------------
step "6. code"
gh="$(ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=10 -T git@github.com </dev/null 2>&1)"
case "$gh" in
    *"successfully authenticated"*) ok github "${gh%%!*}!" ;;
    *) die github "this device cannot reach the private repos: ${gh:-no answer}. Add ~/.ssh/id_ed25519.pub on GitHub (guide 18 section 5)" ;;
esac
case "$(git -C "$EDGE" remote get-url origin 2>/dev/null)" in
    git@github.com:*) ok "edge remote" "$(git -C "$EDGE" remote get-url origin)" ;;
    *) if need "edge remote" "switch origin to SSH"; then
           git -C "$EDGE" remote set-url origin git@github.com:dgholmes/roverhub-edge.git \
               && did "edge remote" "origin -> git@github.com:dgholmes/roverhub-edge.git"
       fi ;;
esac
edge_branch="$(git -C "$EDGE" rev-parse --abbrev-ref HEAD)"
ok roverhub-edge "$edge_branch @ $(git -C "$EDGE" rev-parse --short HEAD)"
if ls "$SDK"/dist/*.whl >/dev/null 2>&1; then
    ok "sdk submodule" "$(git -C "$SDK" describe --tags --always 2>/dev/null)"
elif need "sdk submodule" "git submodule update --init --recursive"; then
    git -C "$EDGE" submodule update --init --recursive --quiet || die "sdk submodule" "update failed"
    did "sdk submodule" "$(git -C "$SDK" describe --tags --always 2>/dev/null)"
fi
if [ -d "$SHARED/.git" ]; then
    ok shared "$(git -C "$SHARED" rev-parse --abbrev-ref HEAD) @ $(git -C "$SHARED" rev-parse --short HEAD)"
else
    # Same branch name as roverhub-edge when shared has one: the bridge and the
    # schemas move together (schema version coupling, root CLAUDE.md).
    sb="${SHARED_BRANCH:-}"
    if [ -z "$sb" ] && git ls-remote --exit-code --heads git@github.com:dgholmes/roverhub-shared.git "$edge_branch" </dev/null >/dev/null 2>&1; then
        sb="$edge_branch"
    fi
    if need shared "git clone roverhub-shared${sb:+ -b $sb} $SHARED"; then
        git clone -q ${sb:+-b "$sb"} git@github.com:dgholmes/roverhub-shared.git "$SHARED" \
            || die shared "clone failed"
        did shared "cloned ${sb:-default branch} @ $(git -C "$SHARED" rev-parse --short HEAD)"
    fi
fi

# --- 7: Dobot DDS middleware + socket buffers -------------------------------
step "7. DDS middleware"
mw_deb="$(ls "$SDK"/dist/dds-middleware-with-thirdparty_*_arm64.deb 2>/dev/null | head -1)"
[ -n "$mw_deb" ] || [ "$CHECK" = 1 ] || die middleware "no arm64 .deb in $SDK/dist"
mw_want="$(basename "${mw_deb:-x_?_}" | sed -E 's/^dds-middleware-with-thirdparty_([^_]+)_.*/\1/')"
mw_have="$(dpkg-query -W -f='${Version}' dds-middleware-with-thirdparty 2>/dev/null)"
if [ -n "$mw_have" ] && [ "$mw_have" = "$mw_want" ]; then
    ok middleware "dds-middleware-with-thirdparty $mw_have (the SDK pin)"
elif need middleware "dpkg -i $(basename "${mw_deb:-?}") (have: ${mw_have:-none})"; then
    sudo dpkg -i "$mw_deb" >/dev/null || { sudo apt-get install -f -y -q >/dev/null && sudo dpkg -i "$mw_deb" >/dev/null; } \
        || die middleware "dpkg -i $mw_deb failed"
    did middleware "dds-middleware-with-thirdparty $mw_want (/dobot_algs/middleware)"
fi
[ -d /dobot_algs/middleware/lib ] || [ "$CHECK" = 1 ] || warn middleware "no /dobot_algs/middleware/lib -- the /joy channel needs it"
rmem="$(cat /proc/sys/net/core/rmem_max 2>/dev/null)"
if [ -f /etc/sysctl.d/60-roverhub-dds.conf ] && [ "${rmem:-0}" -ge "$RMEM_MAX" ]; then
    ok sysctl "net.core.rmem_max $rmem, persisted"
elif need sysctl "net.core.rmem_max -> $RMEM_MAX, /etc/sysctl.d/60-roverhub-dds.conf"; then
    # The same file and value scripts/setup_dds_env.sh writes when it can sudo.
    printf 'net.core.rmem_max = %s\n' "$RMEM_MAX" | sudo tee /etc/sysctl.d/60-roverhub-dds.conf >/dev/null \
        && sudo sysctl -q -w "net.core.rmem_max=$RMEM_MAX" \
        && did sysctl "net.core.rmem_max $RMEM_MAX (camera frames over DDS)" || die sysctl "could not set rmem_max"
fi

# --- 8: network profiles + the DDS config -----------------------------------
step "8. network"
onboard_if="" usb_ifs=()
for d in $(nmcli -t -f DEVICE,TYPE device status 2>/dev/null | awk -F: '$2=="ethernet"{print $1}'); do
    case "$(readlink -f "/sys/class/net/$d/device" 2>/dev/null)" in
        */usb*) usb_ifs+=("$d") ;;
        "") ;;
        *) [ -z "$onboard_if" ] && onboard_if="$d" ;;
    esac
done
default_if="$(ip route show default 2>/dev/null | awk '{for (i=1;i<=NF;i++) if ($i=="dev") {print $(i+1); exit}}')"

con_exists() { nmcli -t -f NAME con show 2>/dev/null | grep -qxF "$1"; }

if [ -z "$onboard_if" ]; then
    warn "robot link" "no onboard Ethernet interface found"
elif con_exists roverhub-robot-link; then
    addr="$(nmcli -g ipv4.addresses con show roverhub-robot-link)"
    [ "$addr" = "$ROBOT_LINK_ADDR" ] && ok "robot link" "roverhub-robot-link $addr on $onboard_if" \
        || warn "robot link" "roverhub-robot-link has $addr, not $ROBOT_LINK_ADDR -- kept"
elif need "robot link" "nmcli: roverhub-robot-link $ROBOT_LINK_ADDR on $onboard_if"; then
    # As rover-jetson's: static, no gateway, IPv6 auto (guide 01).
    sudo nmcli con add type ethernet ifname "$onboard_if" con-name roverhub-robot-link \
        ipv4.method manual ipv4.addresses "$ROBOT_LINK_ADDR" ipv6.method auto \
        connection.autoconnect yes connection.autoconnect-priority 10 >/dev/null \
        || die "robot link" "nmcli con add failed"
    did "robot link" "roverhub-robot-link $ROBOT_LINK_ADDR on $onboard_if"
fi
if [ -n "$onboard_if" ] && con_exists roverhub-robot-link; then
    if [ "$default_if" = "$onboard_if" ]; then
        todo "robot link" "$onboard_if carries this device's default route (office LAN?); the profile takes over when it is on the robot's cable"
    elif [ "$(cat "/sys/class/net/$onboard_if/carrier" 2>/dev/null)" = 1 ]; then
        if nmcli -t -f NAME con show --active | grep -qxF roverhub-robot-link; then
            ok "robot link" "up"
        elif need "robot link" "nmcli con up roverhub-robot-link"; then
            sudo nmcli con up roverhub-robot-link >/dev/null && did "robot link" "up"
        fi
    else
        todo "robot link" "no cable on $onboard_if: comes up by itself when the robot is cabled"
    fi
fi

if con_exists roverhub-lidar-link; then
    ok "lidar link" "roverhub-lidar-link $(nmcli -g ipv4.addresses con show roverhub-lidar-link) on $(nmcli -g connection.interface-name con show roverhub-lidar-link)"
else
    lif="$LIDAR_IFACE"
    if [ -z "$lif" ] && [ ${#usb_ifs[@]} -eq 1 ]; then lif="${usb_ifs[0]}"; fi
    if [ -z "$lif" ] && [ ${#usb_ifs[@]} -gt 1 ]; then
        todo "lidar link" "several USB NICs (${usb_ifs[*]}): re-run with LIDAR_IFACE=<the lidar's>"
    elif [ -z "$lif" ]; then
        todo "lidar link" "lidar USB adapter not plugged in: plug it in and re-run (guide 11 section 3)"
    elif need "lidar link" "nmcli: roverhub-lidar-link $LIDAR_LINK_ADDR on $lif"; then
        # never-default: a second wired link must not take the uplink's route.
        sudo nmcli con add type ethernet ifname "$lif" con-name roverhub-lidar-link \
            ipv4.method manual ipv4.addresses "$LIDAR_LINK_ADDR" ipv4.never-default yes \
            ipv6.method disabled connection.autoconnect yes >/dev/null \
            || die "lidar link" "nmcli con add failed"
        sudo nmcli con up roverhub-lidar-link >/dev/null 2>&1
        did "lidar link" "roverhub-lidar-link $LIDAR_LINK_ADDR on $lif"
    fi
fi
lidar_if="$(nmcli -g connection.interface-name con show roverhub-lidar-link 2>/dev/null)"
if [ -n "$lidar_if" ] && [ "$(ip route show default | awk '{for (i=1;i<=NF;i++) if ($i=="dev") print $(i+1)}' | head -1)" = "$lidar_if" ]; then
    die "lidar link" "the default route went to the lidar NIC $lidar_if -- the uplink is lost (guide 11 section 8)"
fi

dds_cfg="$HOME/.config/roverhub/cyclonedds.xml"
dds_if="$(ip route get 192.168.5.2 2>/dev/null | grep -v ' via ' | awk '{for (i=1;i<=NF;i++) if ($i=="dev") {print $(i+1); exit}}')"
if [ -f "$dds_cfg" ] && [ -n "$dds_if" ] && grep -q "NetworkInterface name=\"$dds_if\"" "$dds_cfg"; then
    ok "dds config" "$dds_cfg binds $dds_if"
elif [ -z "$dds_if" ]; then
    todo "dds config" "robot not reachable on a wired link: with the robot cabled and on, run scripts/setup_dds_env.sh --write-only, then restart the bridge"
elif need "dds config" "scripts/setup_dds_env.sh --write-only ($dds_if)"; then
    bash "$EDGE/scripts/setup_dds_env.sh" --write-only >/dev/null 2>&1 \
        && did "dds config" "$dds_cfg binds $dds_if" \
        || todo "dds config" "setup_dds_env.sh refused -- run it by hand to read why"
fi

# --- 9: the bridge venv -----------------------------------------------------
step "9. bridge venv"
if [ -x "$VPY" ]; then
    ok venv "$BRIDGE/.venv"
elif need venv "python3 -m venv $BRIDGE/.venv"; then
    python3 -m venv "$BRIDGE/.venv" || die venv "could not create (python3.10-venv?)"
    did venv "$BRIDGE/.venv"
fi
if [ "$CHECK" = 0 ]; then
    "$VPY" -m pip install -q -r "$BRIDGE/requirements.txt" || die pip "requirements.txt failed"
    ok requirements "robot_bridge/requirements.txt satisfied"
fi
# where does a module come from? (empty when it does not import)
mod_path() { [ -x "$VPY" ] && (cd /tmp && "$VPY" -c "import $1 as m; print(m.__file__)" 2>/dev/null); }
case "$(mod_path dobot_quad)" in
    "$SDK"/*) ok sdk "dobot_quad from the vendored SDK" ;;
    *) if need sdk "pip install -e vendor/dobot_quad_sdk/high_level/python"; then
           "$VPY" -m pip install -q -e "$SDK/high_level/python" || die sdk "pip install -e failed"
           did sdk "dobot_quad (editable, vendored SDK)"
       fi ;;
esac
proto="$SDK/high_level/python/dobot_quad/proto"
if [ ! -f "$proto/grpc_service_pb2_grpc.py" ] && need "sdk grpc stubs" "generate from grpc_service.proto"; then
    # The same two commands as update_edge.sh step 5b.
    "$VPY" -m grpc_tools.protoc -I"$proto" --python_out="$proto" --grpc_python_out="$proto" "$proto/grpc_service.proto" \
        && sed -i 's/^import grpc_service_pb2 as grpc__service__pb2/from . import grpc_service_pb2 as grpc__service__pb2/' \
            "$proto/grpc_service_pb2_grpc.py" \
        && did "sdk grpc stubs" "generated" || die "sdk grpc stubs" "protoc failed"
fi
case "$(mod_path shared.schemas)" in
    "$SHARED"/*) ok shared "shared.schemas from $SHARED" ;;
    *) if need shared "pip install -e $SHARED"; then
           "$VPY" -m pip install -q -e "$SHARED" || die shared "pip install -e failed"
           did shared "roverhub-shared (editable, $SHARED)"
       fi ;;
esac
whl="$(ls "$SDK"/dist/dds_middleware_python-*-linux_aarch64.whl 2>/dev/null | head -1)"
whl_want="$(basename "${whl:-x-?-}" | sed -E 's/^dds_middleware_python-([^-]+)-.*/\1/')"
whl_have="$([ -x "$VPY" ] && "$VPY" -c 'from importlib.metadata import version; print(version("dds_middleware_python"))' 2>/dev/null)"
if [ -n "$whl_have" ] && [ "$whl_have" = "$whl_want" ]; then
    ok wheel "dds_middleware_python $whl_have (the SDK pin)"
elif need wheel "pip install $(basename "${whl:-?}") (have: ${whl_have:-none})"; then
    [ -n "$whl" ] || die wheel "no aarch64 wheel in $SDK/dist"
    "$VPY" -m pip install -q --force-reinstall --no-deps "$whl" || die wheel "pip install failed"
    did wheel "dds_middleware_python $whl_want"
fi
if [ "$CHECK" = 0 ]; then
    (cd /tmp && "$VPY" -c 'import dobot_quad, shared.schemas, dds_middleware_python' 2>/dev/null) \
        && ok imports "dobot_quad, shared.schemas, dds_middleware_python" \
        || die imports "the bridge venv cannot import its SDK (libyaml-cpp? guide 06 section 9)"
fi
if [ ! -d /dobot_algs/middleware/lib ]; then
    [ "$CHECK" = 1 ] || warn joy "no /dobot_algs/middleware: skipped install_joy_publisher.sh"
elif [ "$("$VPY" -c 'from importlib.metadata import version; print(version("cyclonedds"))' 2>/dev/null)" = 0.10.5 ]; then
    ok joy "cyclonedds 0.10.5 for /joy in the venv"
elif need joy "scripts/install_joy_publisher.sh (cyclonedds 0.10.5, then a read-only probe)"; then
    bash "$EDGE/scripts/install_joy_publisher.sh" >"$STATE_DIR/joy.log" 2>&1
    case $? in
        0) did joy "cyclonedds 0.10.5; the robot's /joy reader is matched" ;;
        2) did joy "cyclonedds 0.10.5"
           todo joy "no /joy reader yet (robot off or not cabled): re-run scripts/install_joy_publisher.sh with the robot on" ;;
        *) warn joy "install_joy_publisher.sh failed: $STATE_DIR/joy.log" ;;
    esac
fi

# --- 10: Livox-SDK2, livox_ros_driver2, FAST-LIO2 (guides 11, 12) -----------
step "10. lidar software"
# grep without -q: under pipefail, -q exits early and ldconfig's SIGPIPE fails the test.
if ldconfig -p 2>/dev/null | grep liblivox_lidar_sdk_shared >/dev/null \
   && [ "$(git -C "$LIVOX_SDK2_DIR" rev-parse HEAD 2>/dev/null)" = "$LIVOX_SDK2_REV" ]; then
    ok livox-sdk2 "${LIVOX_SDK2_REV:0:7} in /usr/local"
elif need livox-sdk2 "build ${LIVOX_SDK2_REV:0:7} and install to /usr/local"; then
    [ -d "$LIVOX_SDK2_DIR/.git" ] || git clone -q https://github.com/Livox-SDK/Livox-SDK2.git "$LIVOX_SDK2_DIR" \
        || die livox-sdk2 "clone failed"
    git -C "$LIVOX_SDK2_DIR" fetch -q origin && git -C "$LIVOX_SDK2_DIR" -c advice.detachedHead=false checkout -q "$LIVOX_SDK2_REV" \
        || die livox-sdk2 "checkout $LIVOX_SDK2_REV failed"
    mkdir -p "$LIVOX_SDK2_DIR/build"
    ( cd "$LIVOX_SDK2_DIR/build" && cmake .. >/dev/null && make -j4 >/dev/null ) || die livox-sdk2 "build failed"
    # ldconfig is not optional: without it the driver builds and then cannot
    # find liblivox_lidar_sdk_shared.so at launch (guide 11 section 5).
    ( cd "$LIVOX_SDK2_DIR/build" && sudo make install >/dev/null ) && sudo ldconfig || die livox-sdk2 "install failed"
    did livox-sdk2 "${LIVOX_SDK2_REV:0:7} installed, ldconfig refreshed"
fi

drv="$LIVOX_WS/src/livox_ros_driver2"
cfg="$drv/config/MID360s_config.json"
if [ ! -d "$drv/.git" ] && need livox-driver "clone livox_ros_driver2 into $LIVOX_WS/src"; then
    mkdir -p "$LIVOX_WS/src"
    git clone -q https://github.com/Livox-SDK/livox_ros_driver2.git "$drv" || die livox-driver "clone failed"
    did livox-driver "cloned"
fi
if [ -d "$drv/.git" ] && [ "$(git -C "$drv" rev-parse HEAD)" != "$LIVOX_DRIVER_REV" ] \
   && need livox-driver "checkout ${LIVOX_DRIVER_REV:0:7}"; then
    git -C "$drv" fetch -q origin
    git -C "$drv" -c advice.detachedHead=false checkout -q "$LIVOX_DRIVER_REV" \
        || die livox-driver "checkout failed (local config edits in the way? git -C $drv status)"
    did livox-driver "at ${LIVOX_DRIVER_REV:0:7}"
fi
lidar_host="${LIDAR_LINK_ADDR%/*}"
if [ -f "$cfg" ]; then
    cfg_lidar="$(sed -n 's/.*"ip" *: *"\([0-9.]*\)".*/\1/p' "$cfg" | head -1)"
    if [ -z "$LIDAR_IP" ] && [ "$cfg_lidar" != 192.168.1.12 ]; then
        LIDAR_IP="$cfg_lidar"            # set on an earlier run
    fi
    if [ -z "$LIDAR_IP" ] && [ -n "$lidar_if" ] && [ "$(cat "/sys/class/net/$lidar_if/carrier" 2>/dev/null)" = 1 ]; then
        # The factory address is 192.168.1.1XX, XX = the serial's last two digits (guide 11 section 4.2).
        found="$( ( for i in $(seq 100 199); do
                        ping -c1 -W1 -I "$lidar_if" "192.168.1.$i" >/dev/null 2>&1 && echo "192.168.1.$i" &
                    done; wait ) | sort -u)"
        if [ "$(printf '%s\n' "$found" | grep -c .)" = 1 ]; then
            LIDAR_IP="$found"
            ok "lidar ip" "found $LIDAR_IP on $lidar_if"
        elif [ -n "$found" ]; then
            todo "lidar ip" "several answered ($(echo $found)): re-run with LIDAR_IP=<the lidar's>"
        fi
    fi
    cfg_host="$(sed -n 's/.*"host_ip" *: *"\([0-9.]*\)".*/\1/p' "$cfg" | head -1)"
    if [ "$cfg_host" != "$lidar_host" ] && need "lidar config" "host_ip $cfg_host -> $lidar_host"; then
        sed -i "s/\"host_ip\"\( *\): *\"${cfg_host//./\\.}\"/\"host_ip\"\1: \"$lidar_host\"/" "$cfg"
        did "lidar config" "host_ip $lidar_host"
    fi
    if [ -z "$LIDAR_IP" ]; then
        todo "lidar ip" "unknown: plug the lidar in and re-run, or LIDAR_IP=192.168.1.1XX (serial's last two digits; guide 11 section 4)"
    elif [ "$cfg_lidar" = "$LIDAR_IP" ]; then
        ok "lidar config" "lidar $LIDAR_IP, host $lidar_host (MID360s_config.json)"
    elif need "lidar config" "lidar ip $cfg_lidar -> $LIDAR_IP"; then
        sed -i "s/\"ip\"\( *\): *\"${cfg_lidar//./\\.}\"/\"ip\"\1: \"$LIDAR_IP\"/" "$cfg"
        did "lidar config" "lidar $LIDAR_IP"
    fi
fi
installed_cfg="$LIVOX_WS/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"
fastlio_rebuild=0
if [ -f "$cfg" ] && [ -f "$installed_cfg" ] && cmp -s "$cfg" "$installed_cfg" \
   && built_at livox_driver.rev "$drv" "$LIVOX_DRIVER_REV"; then
    ok livox-driver "built, config installed"
elif [ -f "$cfg" ] && [ -f /opt/ros/humble/setup.bash ] && need livox-driver "./build.sh humble"; then
    # build.sh wipes ~/livox_ws/install and builds the whole workspace in
    # parallel; hide FAST_LIO from it and rebuild that alone, with -j1, below.
    [ -d "$LIVOX_WS/src/FAST_LIO" ] && touch "$LIVOX_WS/src/FAST_LIO/COLCON_IGNORE"
    with_ros bash -c "cd '$drv' && ./build.sh humble" >"$STATE_DIR/livox_driver_build.log" 2>&1
    rc=$?
    rm -f "$LIVOX_WS/src/FAST_LIO/COLCON_IGNORE"
    [ $rc -eq 0 ] && [ -f "$LIVOX_WS/install/livox_ros_driver2/share/livox_ros_driver2/package.xml" ] \
        || die livox-driver "build failed: $STATE_DIR/livox_driver_build.log"
    stamp_set livox_driver.rev "$LIVOX_DRIVER_REV"
    fastlio_rebuild=1
    did livox-driver "built ${LIVOX_DRIVER_REV:0:7} (log: $STATE_DIR/livox_driver_build.log)"
fi

fl="$LIVOX_WS/src/FAST_LIO"
if [ ! -d "$fl/.git" ] && need fast-lio "clone FAST_LIO (ROS2 branch) into $LIVOX_WS/src"; then
    git clone -q --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git "$fl" || die fast-lio "clone failed"
    did fast-lio "cloned"
fi
if [ -d "$fl/.git" ] && [ "$(git -C "$fl" rev-parse HEAD)" != "$FAST_LIO_REV" ] && need fast-lio "checkout ${FAST_LIO_REV:0:7}"; then
    git -C "$fl" fetch -q origin && git -C "$fl" -c advice.detachedHead=false checkout -q "$FAST_LIO_REV" \
        || die fast-lio "checkout failed"
    did fast-lio "at ${FAST_LIO_REV:0:7}"
fi
if [ -d "$fl/.git" ] && [ ! -f "$fl/include/ikd-Tree/ikd_Tree.h" ] && [ ! -d "$fl/include/ikd-Tree/ikd-Tree" ] \
   && need fast-lio "git submodule update (ikd-Tree)"; then
    git -C "$fl" submodule update --init --recursive -q || die fast-lio "submodule update failed"
fi
if [ -f "$fl/src/laserMapping.cpp" ] && ! grep -q "RoverHub: nobody listens" "$fl/src/laserMapping.cpp" \
   && need fast-lio "patch laserMapping.cpp (scripts/patches/fast_lio_imu_queue.py)"; then
    python3 "$EDGE/scripts/patches/fast_lio_imu_queue.py" "$fl/src/laserMapping.cpp" \
        || die fast-lio "the patch did not apply: is FAST_LIO at ${FAST_LIO_REV:0:7}?"
    fastlio_rebuild=1
    did fast-lio "patched (IMU queue, no whole-map copy)"
fi
if [ -f "$LIVOX_WS/install/fast_lio/share/fast_lio/package.xml" ] && [ "$fastlio_rebuild" = 0 ] \
   && [ "$(stamp_get fast_lio.rev)" = "$FAST_LIO_BUILD" ]; then
    ok fast-lio "built"
elif [ -d "$fl/.git" ] && [ -f "$LIVOX_WS/install/setup.bash" ] && need fast-lio "colcon build fast_lio (-j1, several minutes)"; then
    # -j1, one worker: laserMapping.cpp alone can take 2-3 GB (guide 12 section 3).
    with_ros bash -c "source '$LIVOX_WS/install/setup.bash' && cd '$LIVOX_WS' && MAKEFLAGS=-j1 colcon build \
        --packages-select fast_lio --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release" \
        >"$STATE_DIR/fast_lio_build.log" 2>&1 \
        && [ -f "$LIVOX_WS/install/fast_lio/share/fast_lio/package.xml" ] \
        || die fast-lio "build failed: $STATE_DIR/fast_lio_build.log"
    stamp_set fast_lio.rev "$FAST_LIO_BUILD"
    did fast-lio "built ${FAST_LIO_REV:0:7} + patch"
fi

# --- 11: nav_ws (guide 15 section 2) ----------------------------------------
step "11. nav_ws"
setup_sum="$(sha1sum "$EDGE/nav_stack/setup.py" 2>/dev/null | cut -c1-40)"
if [ "$(readlink "$NAV_WS/src/nav_stack" 2>/dev/null)" = "$EDGE/nav_stack" ] \
   && [ -f "$NAV_WS/install/setup.bash" ] \
   && { [ "$(stamp_get nav_stack.setup)" = "$setup_sum" ] \
        || { [ -z "$(stamp_get nav_stack.setup)" ] \
             && [ -n "$(find "$NAV_WS/install/nav_stack" -newer "$EDGE/nav_stack/setup.py" -print -quit 2>/dev/null)" ]; }; }; then
    # (No stamp: built by hand, as on rover-jetson -- current if built after setup.py last changed.)
    ok nav_ws "nav_stack built (symlink-install; a git pull is enough until setup.py changes)"
elif [ -f /opt/ros/humble/setup.bash ] && need nav_ws "colcon build --symlink-install nav_stack"; then
    mkdir -p "$NAV_WS/src" && ln -sfn "$EDGE/nav_stack" "$NAV_WS/src/nav_stack"
    with_ros bash -c "cd '$NAV_WS' && colcon build --symlink-install --packages-select nav_stack" \
        >"$STATE_DIR/nav_ws_build.log" 2>&1 || die nav_ws "build failed: $STATE_DIR/nav_ws_build.log"
    stamp_set nav_stack.setup "$setup_sum"
    did nav_ws "built"
fi

# --- 12: robot_bridge/.env --------------------------------------------------
step "12. bridge .env"
if [ -f "$BRIDGE/.env" ]; then
    ok .env "$BRIDGE/.env exists (never overwritten)"
elif need .env "write $BRIDGE/.env from deploy/bridge.env.jetson.example"; then
    install -m 600 "$EDGE/deploy/bridge.env.jetson.example" "$BRIDGE/.env" || die .env "could not write"
    did .env "$BRIDGE/.env from deploy/bridge.env.jetson.example (mode 600)"
fi
if [ -f "$BRIDGE/.env" ]; then
    unfilled="$(sed -n 's/^\([A-Z_][A-Z0-9_]*\)=.*CHANGE_ME.*/\1/p' "$BRIDGE/.env" | tr '\n' ' ')"
    [ -n "$unfilled" ] && todo .env "fill in ${unfilled}in $BRIDGE/.env (nano; guide 18 section 6)"
    if [ -f "$BRIDGE/mode-dev.env" ] || [ -f "$BRIDGE/mode-cloud.env" ]; then
        # Connection modes (roverhub-mode): the key lives in each mode's file.
        for mode_file in "$BRIDGE/mode-dev.env" "$BRIDGE/mode-cloud.env"; do
            [ -f "$mode_file" ] || continue
            grep -qE "^CLOUD_API_KEY=['\"]?[^'\" ]" "$mode_file" \
                || todo .env "CLOUD_API_KEY is empty in $mode_file: set this robot's key for that mode"
        done
    else
        grep -qE '^CLOUD_API_KEY=.+' "$BRIDGE/.env" \
            || todo .env "CLOUD_API_KEY is empty: set this robot's device key once the cloud's sign-in is on"
    fi
fi

# --- 13: firmware boot order (guide 11 section 3.1, guide 18 section 8) -----
step "13. boot order"
# Two firmware settings (guide 11 section 3.1, verified on rover-jetson
# 2026-11-19). First "add new devices to the BOTTOM of the boot order"
# (NewDeviceHierarchy = 00; factory 01 = top). Set before the lidar adapter is
# ever plugged in, its network-boot entries then land behind the drive at once.
# Reordering alone does not hold: with the variable at 01 the firmware deletes
# and re-creates the adapter's entries at the front on the next start.
ndh=/sys/firmware/efi/efivars/NewDeviceHierarchy-781e084c-a330-417c-b678-38e696380cb9
ndh_val="$(od -An -tx1 "$ndh" 2>/dev/null | tr -s ' ' | sed 's/^ //;s/ $//')"
case "$ndh_val" in
    "07 00 00 00 00") ok "new boot devices" "added at the bottom (NewDeviceHierarchy 00)" ;;
    "") warn "new boot devices" "no $ndh -- set it in the UEFI menu instead (guide 11 section 3.1, fallback)" ;;
    *) if need "new boot devices" "NewDeviceHierarchy ${ndh_val##* } -> 00 (bottom)"; then
           # The first four bytes are the variable's attributes and are written with it.
           sudo chattr -i "$ndh" \
               && printf '\x07\x00\x00\x00\x00' | sudo dd of="$ndh" bs=5 status=none \
               && [ "$(od -An -tx1 "$ndh" | tr -s ' ' | sed 's/^ //;s/ $//')" = "07 00 00 00 00" ] \
               && did "new boot devices" "NewDeviceHierarchy 00: new adapters go behind the drive" \
               || todo "new boot devices" "the efivar write failed: set it in the UEFI menu (guide 11 section 3.1, fallback)"
       fi ;;
esac
efi="$(efibootmgr 2>/dev/null)"
cur="$(printf '%s\n' "$efi" | sed -n 's/^BootCurrent: //p')"
order="$(printf '%s\n' "$efi" | sed -n 's/^BootOrder: //p')"
label_of() { printf '%s\n' "$efi" | sed -n "s/^Boot$1\*\{0,1\} *//p"; }
root_disk="$(lsblk -no PKNAME "$(findmnt -no SOURCE /)" 2>/dev/null)"
root_model="$(lsblk -dno MODEL "/dev/$root_disk" 2>/dev/null | sed 's/ *$//')"
if [ -z "$cur" ] || [ -z "$order" ]; then
    warn "boot order" "efibootmgr gave no BootCurrent/BootOrder"
else
    early=() rest=()
    seen_cur=0
    for b in ${order//,/ }; do
        if [ "$b" = "$cur" ]; then seen_cur=1; continue; fi
        rest+=("$b")
        if [ $seen_cur = 0 ]; then
            case "$(label_of "$b")" in *PXE*|*HTTP*) early+=("$b") ;; esac
        fi
    done
    if [ ${#early[@]} -eq 0 ]; then
        ok "boot order" "the drive ($cur) is ahead of every network-boot entry"
        [ ${#usb_ifs[@]} -eq 0 ] && [ "$ndh_val" != "07 00 00 00 00" ] && [ "$CHECK" = 0 ] \
            && todo "boot order" "re-run once the lidar adapter has been plugged in: the firmware adds its network-boot entries then (guide 18 section 8)"
    else
        case "$(label_of "$cur")" in
            *"${root_model:-no-model}"*)
                # Every entry stays in the list and stays switched on: -A or -B
                # makes the firmware re-create them (guide 11 section 3.1).
                if need "boot order" "drive $cur first (network entries ${early[*]} move behind it)"; then
                    new="$(IFS=,; echo "$cur,${rest[*]}")"
                    sudo efibootmgr -o "$new" >/dev/null || die "boot order" "efibootmgr -o failed"
                    did "boot order" "BootOrder $order -> $new"
                fi ;;
            *)  todo "boot order" "network entries ${early[*]} come before the booted entry $cur ($(label_of "$cur")), which is not the root drive (${root_model:-?}) -- guide 18 section 8" ;;
        esac
    fi
fi

# --- done ---------------------------------------------------------------------
summary
if [ "$CHECK" = 0 ]; then
    echo
    echo "Next (provision_jetson.sh does these for you): the dev-machine install"
    echo "scripts for go2rtc, perception, the nav unit and the bridge unit, then"
    echo "  scripts/provision_jetson_device.sh --units <the staged units>"
fi
[ ${#TODOS[@]} -eq 0 ] && [ ! -s "$REBOOT_FILE" ] && exit 0
exit 2
