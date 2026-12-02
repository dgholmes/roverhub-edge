#!/usr/bin/env bash
# Collect everything needed to diagnose a localisation failure into ONE text
# file, from a Mac or PC, over ssh.
#
#   scripts/collect_diag.sh rover@10.77.0.11            # -> rover-diag-<stamp>.txt
#   scripts/collect_diag.sh rover@10.77.0.11 out.txt
#
# READ-ONLY on the device: every command is a query. It starts, stops and
# commands nothing, and is safe against a live bridge and a standing robot.
# Never uses `pkill -f` (guide 15 section 8).
#
# Secrets never leave the device: any *KEY / *TOKEN / *PASSWORD / *SECRET /
# *PSK value in a .env is replaced with <redacted> on the device, before the
# text is sent back.
set -u

DEV="${1:-}"
OUT="${2:-rover-diag-$(date +%Y%m%d-%H%M%S).txt}"

if [ -z "$DEV" ]; then
  echo "usage: $0 user@host [outfile]" >&2
  echo "  e.g. $0 rover@10.77.0.11" >&2
  exit 2
fi

REMOTE=$(cat <<'EOS'
set -u
REDACT='s/^([A-Za-z_]*(KEY|TOKEN|PASSWORD|SECRET|PSK)[A-Za-z_]*)=.*/\1=<redacted>/'
sec() { printf '\n\n===== %s =====\n' "$1"; }
run() { sec "$1"; shift; "$@" 2>&1 | head -"${HEAD:-200}"; }

sec "host and time"
hostname; echo "uptime since: $(uptime -s)"; echo "date: $(date)"
timedatectl 2>&1 | head -8

sec "services"
systemctl is-active roverhub-bridge roverhub-nav roverhub-perception 2>&1
systemctl status roverhub-bridge --no-pager -l 2>&1 | head -18
systemctl status roverhub-nav --no-pager -l 2>&1 | head -18

sec "bridge log, THIS BOOT (localisation lines)"
journalctl -u roverhub-bridge -b --no-pager 2>&1 \
  | grep -iE 'clock:|pose_memory|nav_link|localis|locate|scan|map|REJECTED' | tail -120

sec "bridge log, THIS BOOT (tail)"
journalctl -u roverhub-bridge -b --no-pager 2>&1 | tail -80

sec "nav log tail"
tail -120 "$HOME/nav_logs/nav.log" 2>&1

sec "state files"
for f in last-pose.json nav_map.json bridge-state.json; do
  echo "--- $HOME/.local/state/roverhub/$f"
  cat "$HOME/.local/state/roverhub/$f" 2>&1
  echo
done

sec "config (redacted)"
for f in "$HOME/.config/roverhub/nav.env" "$HOME/roverhub/roverhub-edge/robot_bridge/.env" /etc/roverhub-broker.conf; do
  echo "--- $f"
  sed -E "$REDACT" "$f" 2>&1 | grep -vE '^\s*#' | grep -v '^$'
  echo
done

sec "maps on disk"
ls -la "$HOME/maps" 2>&1 | head -40
find "$HOME/maps" -maxdepth 2 -type f \( -name '*.yaml' -o -name '*.pgm' \) -exec ls -la {} \; 2>&1 | head -40

sec "active map: yaml and occupancy histogram"
MAPYAML=$(python3 - <<'PY' 2>/dev/null
import json, os
p = os.path.expanduser("~/.local/state/roverhub/nav_map.json")
try:
    d = json.load(open(p))
except Exception:
    raise SystemExit
for k in ("map_yaml", "localisation_yaml", "nav_map_yaml", "yaml"):
    if d.get(k):
        print(d[k]); break
PY
)
[ -z "${MAPYAML:-}" ] && MAPYAML=$(grep -E '^NAV_MAP_YAML=' "$HOME/.config/roverhub/nav.env" 2>/dev/null | cut -d= -f2-)
echo "map yaml: ${MAPYAML:-<none found>}"
[ -n "${MAPYAML:-}" ] && cat "$MAPYAML" 2>&1
PGM=$(dirname "${MAPYAML:-/nonexistent}")/$(grep -E '^image:' "${MAPYAML:-/nonexistent}" 2>/dev/null | awk '{print $2}')
echo "pgm: $PGM"
python3 - "$PGM" <<'PY' 2>&1
import sys
# A sparse or near-empty localisation map is the classic cause of a scan that
# matches nothing anywhere (fit well under MIN_FIT 0.50 at every pose).
try:
    raw = open(sys.argv[1], 'rb').read()
except Exception as e:
    print("could not read the pgm:", e); raise SystemExit
if not raw.startswith(b'P5'):
    print("not a binary P5 pgm"); raise SystemExit
tok, i = [], 2
while len(tok) < 3 and i < len(raw):
    while i < len(raw) and raw[i:i+1].isspace(): i += 1
    if raw[i:i+1] == b'#':
        while i < len(raw) and raw[i:i+1] != b'\n': i += 1
        continue
    s = i
    while i < len(raw) and not raw[i:i+1].isspace(): i += 1
    tok.append(raw[s:i])
i += 1
w, h, _ = (int(t) for t in tok)
px = raw[i:i + w * h]
occ = sum(1 for b in px if b < 65)       # black  -> occupied
free = sum(1 for b in px if b > 220)     # white  -> free
unk = len(px) - occ - free               # grey   -> unknown
print(f"size {w}x{h} = {w*h} cells")
print(f"occupied {occ} ({100.0*occ/max(1,len(px)):.2f}%)")
print(f"free     {free} ({100.0*free/max(1,len(px)):.2f}%)")
print(f"unknown  {unk} ({100.0*unk/max(1,len(px)):.2f}%)")
if occ < 500:
    print("WARNING: almost no occupied cells -- nothing can localise against this map")
PY

sec "ROS: topics, scan rate, lidar transform"
if [ -f /opt/ros/humble/setup.bash ]; then
  set +u; . /opt/ros/humble/setup.bash; set -u
  [ -f "$HOME/nav_ws/install/setup.bash" ] && { set +u; . "$HOME/nav_ws/install/setup.bash"; set -u; }
  timeout 10 ros2 topic list 2>&1 | head -40
  echo "--- /scan rate"
  timeout 8 ros2 topic hz /scan --once 2>&1 | tail -4
  echo "--- base_link -> livox_level"
  timeout 8 ros2 run tf2_ros tf2_echo base_link livox_level 2>&1 | head -14
  echo "--- /scan sanity (how much of the scan returns anything)"
  timeout 10 ros2 topic echo /scan --once --field ranges 2>/dev/null \
    | tr -d '[]' | tr ',' '\n' | python3 -c "
import sys, math
v=[]
for l in sys.stdin:
    l=l.strip()
    if not l: continue
    try: v.append(float(l))
    except ValueError: pass
good=[x for x in v if math.isfinite(x) and x>0.0]
print(f'bins {len(v)}, with a return {len(good)} ({100.0*len(good)/max(1,len(v)):.1f}%)')
if good:
    good.sort()
    print(f'min {good[0]:.2f} m  median {good[len(good)//2]:.2f} m  max {good[-1]:.2f} m')
    near=[x for x in good if x < 0.8]
    print(f'returns under 0.8 m: {len(near)} bins  <-- a pole or mast on the robot shows up here')
" 2>&1
else
  echo "no /opt/ros/humble -- skipping the ROS checks"
fi

sec "wifi power saving"
cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt 2>&1
EOS
)

echo "collecting from $DEV ..." >&2
# BatchMode off: the device may ask for a password.
ssh -o ConnectTimeout=10 "$DEV" "bash -s" <<<"$REMOTE" > "$OUT" 2>&1
rc=$?
echo "wrote $OUT ($(wc -l < "$OUT" | tr -d ' ') lines)" >&2
exit $rc
