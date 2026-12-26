#!/bin/bash
# Record one rig trial from the spoon over USB (no Python packages needed).
# Usage:  ./log_trial.sh <axis> <freqHz> <mode 0-4> <trial#> [seconds]
#   e.g.  ./log_trial.sh pitch 6 3 1 20     -> data/pitch_6Hz_mode3_t01.csv
# Modes: 0 OFF, 1 REACTIVE, 2 PREDICT_FIXED, 3 PREDICT_AUTO, 4 PREDICT_CAL (startup calibration only)
set -e
AXIS=$1; F=$2; MODE=$3; T=$4; SECS=${5:-20}
PORT=$(ls /dev/cu.usbmodem* 2>/dev/null | head -1)
if [ -z "$PORT" ]; then echo "Spoon not found. Plug the XIAO into this Mac."; exit 1; fi
mkdir -p data
OUT=$(printf "data/%s_%sHz_mode%s_t%02d.csv" "$AXIS" "$F" "$MODE" "$T")
stty -f "$PORT" 921600 raw -echo
exec 3<>"$PORT"                       # keep the port open for the whole trial
cat <&3 > "$OUT.raw" &
CAT=$!
sleep 1
printf "%s" "$MODE" >&3               # set mode
sleep 4                               # let the tracker lock on (not recorded as data)
printf "l" >&3                        # logging ON
sleep "$SECS"
printf "l" >&3                        # logging OFF
sleep 0.3
kill $CAT 2>/dev/null || true
exec 3>&-
grep -E '^[0-9]+,' "$OUT.raw" > "$OUT" || true
rm -f "$OUT.raw"
echo "saved $OUT ($(wc -l < "$OUT") rows)"
