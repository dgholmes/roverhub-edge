#!/usr/bin/env bash
# Let the bridge set this device's system clock from the console's (once per
# device; needs sudo). Adds AmbientCapabilities=CAP_SYS_TIME to the installed
# roverhub-bridge.service with a drop-in, so it works whether or not the unit
# itself was reinstalled from deploy/. See robot_bridge/clock_setter.py.
#
# Run ON the device:  bash ~/roverhub/roverhub-edge/scripts/install_clock_sync.sh
# It restarts the bridge, which lies a standing robot down (KillSignal=SIGINT).
set -euo pipefail

DROPIN_DIR=/etc/systemd/system/roverhub-bridge.service.d
DROPIN="$DROPIN_DIR/clock.conf"

if [[ "$(uname -s)" != Linux ]]; then
  echo "Run this on the edge device, not here." >&2
  exit 1
fi

sudo mkdir -p "$DROPIN_DIR"
printf '[Service]\n# Set the system clock from the backend (clock_setter.py)\nAmbientCapabilities=CAP_SYS_TIME\n' \
  | sudo tee "$DROPIN" >/dev/null
sudo systemctl daemon-reload
sudo systemctl restart roverhub-bridge.service

pid=$(systemctl show -p MainPID --value roverhub-bridge.service)
if [[ "$pid" != 0 ]] && grep -q '^CapEff:' "/proc/$pid/status"; then
  eff=$(awk '/^CapEff:/ {print $2}' "/proc/$pid/status")
  if (( (16#$eff >> 25) & 1 )); then
    echo "OK: the bridge (PID $pid) may set the clock. It steps it within 30 s when it is off by more than 30 s."
    exit 0
  fi
fi
echo "The bridge restarted, but CAP_SYS_TIME is not in its effective set. Check: systemctl cat roverhub-bridge.service" >&2
exit 1
