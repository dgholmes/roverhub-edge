#!/usr/bin/env bash
# Copy a survey's raw recording straight from the edge device to this PC, over
# SSH -- the way round the server (2026-12-10). The server copy and the
# console's Download are the usual path (robot_bridge/recording_upload.py);
# this is for a recording the server does not have, or a PC on the robot's
# LAN with no cloud.
#
#   scripts/pull_recording.sh <survey_id> [dest]
#   EDGE_HOST=rover@10.0.12.101 scripts/pull_recording.sh survey-20261129-135408-07f1 ~/recordings
#
# Copies <SURVEY_ROOT>/<survey_id>/{bag,cameras,map.pcd,survey.json} (whichever
# are there) into [dest]/<survey_id>/ (dest defaults to the current
# directory). With rsync on both ends it is resumable: run it again after a cut
# and it goes on (--partial) instead of starting over. Without rsync, scp -r
# copies it whole.
#
# READ-ONLY on the device: it reads files and changes nothing there.
# EDGE_HOST (default rover@10.0.12.116), EDGE_SURVEY_ROOT (default ~/surveys).
set -euo pipefail

SURVEY_ID="${1:-}"
DEST="${2:-.}"
HOST="${EDGE_HOST:-rover@10.0.12.116}"
ROOT="${EDGE_SURVEY_ROOT:-surveys}"   # relative to the device user's home

if [ -z "$SURVEY_ID" ] || [ "$SURVEY_ID" = "-h" ] || [ "$SURVEY_ID" = "--help" ]; then
  echo "usage: $0 <survey_id> [dest]   (EDGE_HOST=$HOST)" >&2
  exit 2
fi
# A survey id names a folder: letters, digits, _ . - only (survey_controller).
if ! printf '%s' "$SURVEY_ID" | grep -Eq '^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$' || [[ "$SURVEY_ID" == *..* ]]; then
  echo "pull_recording: '$SURVEY_ID' is not a survey id (letters, digits, _ . -)" >&2
  exit 2
fi

SRC="$ROOT/$SURVEY_ID"
# What is there, and how big (one ssh round trip).
PARTS=$(ssh -o BatchMode=yes "$HOST" "cd \"$SRC\" 2>/dev/null || exit 3; \
  for p in bag cameras map.pcd survey.json RECORDING_COPIED; do [ -e \"\$p\" ] && echo \"\$p\"; done" ) || {
  code=$?
  if [ "$code" = 3 ]; then echo "pull_recording: $HOST has no survey $SRC" >&2; else
    echo "pull_recording: could not reach $HOST (ssh exit $code)" >&2; fi
  exit 1
}
if ! printf '%s\n' "$PARTS" | grep -Eq '^(bag|cameras|map\.pcd)$'; then
  echo "pull_recording: survey $SURVEY_ID on $HOST has no recording left (bag/, cameras/, map.pcd)." >&2
  echo "  If the console shows it On the server, download it there instead." >&2
  exit 1
fi
SIZE=$(ssh -o BatchMode=yes "$HOST" "cd \"$SRC\" && du -shc $(printf '%s ' $PARTS) | tail -1 | cut -f1")
echo "pulling $SURVEY_ID from $HOST ($SIZE: $(echo $PARTS | tr '\n' ' '))"

mkdir -p "$DEST/$SURVEY_ID"
if command -v rsync >/dev/null 2>&1 && ssh -o BatchMode=yes "$HOST" "command -v rsync" >/dev/null 2>&1; then
  # -R keeps bag/ and cameras/ as they are under the survey's folder.
  args=()
  for p in $PARTS; do args+=("$HOST:$SRC/./$p"); done
  rsync -aR --partial --info=progress2 "${args[@]}" "$DEST/$SURVEY_ID/"
else
  echo "(no rsync on one end: scp copies it whole, and a cut starts over)"
  for p in $PARTS; do scp -r -o BatchMode=yes "$HOST:$SRC/$p" "$DEST/$SURVEY_ID/"; done
fi
echo "done: $DEST/$SURVEY_ID"
