#!/usr/bin/env bash
#
# IMX500 hardware test for the de_perceive 'imx500_udp' backend.
# Run on a Raspberry Pi with an IMX500 AI camera and the DroneEngage
# rpicam-apps build (carries the object_detect_de_udp post-proc stage).
#
#   IMX500 sensor -> rpicam-vid --post-process-file imx500_mobilenet_ssd.json
#       -> object_detect_de_udp UDP packets :12347 (DE wire format)
#       -> de_perceive (backend imx500_udp) -> de_comm -> bus tap
#
# Prints PASS when real 6546 observation frames with detections are
# captured, and leaves everything stopped afterwards.
#
# Env knobs:
#   RUN_DIR          working dir               (default /tmp/imx500_live)
#   RPICAM_VID       custom rpicam-vid binary  (required)
#   POSTPROC_JSON    post-proc json            (default /usr/local/share/rpi-camera-assets/imx500_mobilenet_ssd.json)
#   DE_COMM_BIN      de_comm binary            (required)
#   PERCEIVE_BIN     imx500_udp-capable de_perceive binary (required)
#   BUS_PORT         module bus port           (default 61100, keep clear of production 60000)
#   RUN_SECONDS      capture window            (default 45)
#   KEEP_RUNNING=1   leave processes up for inspection
#
set -u
cd "$(dirname "$0")"

RUN_DIR="${RUN_DIR:-/tmp/imx500_live}"
RPICAM_VID="${RPICAM_VID:-$HOME/rpicam-apps/build/apps/rpicam-vid}"
POSTPROC_JSON="${POSTPROC_JSON:-/usr/local/share/rpi-camera-assets/imx500_mobilenet_ssd.json}"
DE_COMM_BIN="${DE_COMM_BIN:-$HOME/de_sim/droneengage_communication/bin/de_comm}"
PERCEIVE_BIN="${PERCEIVE_BIN:-./de_perceive_imx}"
BUS_PORT="${BUS_PORT:-61100}"
RUN_SECONDS="${RUN_SECONDS:-45}"
DE_DATABUS_PY="${DE_DATABUS_PY:-$RUN_DIR/de_databus}"

PIDS=()
cleanup() {
    for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill "$p" 2>/dev/null; done
    sleep 0.5
    for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -9 "$p" 2>/dev/null; done
    echo "[imx500] logs in $RUN_DIR"
}
trap cleanup EXIT

for b in "$RPICAM_VID" "$POSTPROC_JSON" "$DE_COMM_BIN" "$PERCEIVE_BIN"; do
    [ -e "$b" ] || { echo "missing: $b"; exit 2; }
done
mkdir -p "$RUN_DIR"

# class_names must match the post-proc json so cls labels are correct
CLASSES=$(python3 - "$POSTPROC_JSON" <<'EOF'
import json, re, sys
txt = open(sys.argv[1]).read()
m = re.search(r'"classes"\s*:\s*(\[.*?\])', txt, re.S)
print(json.dumps(json.loads(m.group(1))))
EOF
)

cat > "$RUN_DIR/de_comm.config.json" <<EOF
{
    "module_id": "MT_1",
    "unit_type": "control_unit",
    "s2s_udp_listening_ip": "0.0.0.0",
    "s2s_udp_listening_port": "$BUS_PORT",
    "s2s_udp_packet_size": "8192",
    "use_unix_socket": false,
    "auth_ip": "127.0.0.1", "auth_port": 19408, "auth_verify_ssl": false,
    "use_local_comm_server": false,
    "userName": "imx@imx.droneengage.com", "accessCode": "imx1234",
    "unitID": "imx1", "groupID": "1",
    "unitDescription": "imx500 hardware test",
    "logger_enabled": false, "sv_force_paged": false
}
EOF

cat > "$RUN_DIR/de_perceive.config.json" <<EOF
{
    "module_id": "AI-Generic-Detection",
    "s2s_udp_target_ip": "127.0.0.1", "s2s_udp_target_port": "$BUS_PORT",
    "s2s_udp_listening_ip": "127.0.0.1", "s2s_udp_listening_port": "61101",
    "s2s_udp_packet_size": "8192",
    "use_unix_socket": false,
    "auto_enable_detection": true,
    "backend": "imx500_udp",
    "cam_id": "IMX500",
    "external_ai_feed_port": 12347,
    "class_names": $CLASSES,
    "track": {"confirm_hits": 2, "max_misses": 20, "iou_min": 0.3, "min_conf": 0.25}
}
EOF

echo '{"module_key": "imx1-de_comm"}'     > "$RUN_DIR/de_comm.local"
echo '{"module_key": "imx1-de_perceive"}' > "$RUN_DIR/de_perceive.config.local"

echo "[imx500] de_comm :$BUS_PORT"
(cd "$RUN_DIR" && exec "$DE_COMM_BIN" -c de_comm.config.json -b de_comm.local \
    > de_comm.log 2>&1) &
PIDS+=($!)
sleep 2

echo "[imx500] de_perceive imx500_udp :12347"
(cd "$RUN_DIR" && exec "$PERCEIVE_BIN" -c de_perceive.config.json \
    --bconfig de_perceive.config.local > de_perceive.log 2>&1) &
PIDS+=($!)
sleep 1

echo "[imx500] bus tap -> $RUN_DIR/bus.jsonl"
DE_COMM_PORT=$BUS_PORT DE_DATABUS_PY="$DE_DATABUS_PY" \
    python3 "$(dirname "$0")/bus_agent.py" tap "$RUN_DIR/bus.jsonl" \
    > "$RUN_DIR/tap.log" 2>&1 &
PIDS+=($!)

echo "[imx500] rpicam-vid + imx500_mobilenet_ssd (udp post-proc)"
"$RPICAM_VID" -t 0 --nopreview --width 1536 --height 864 --framerate 15 \
    --codec yuv420 --post-process-file "$POSTPROC_JSON" -o - \
    > /dev/null 2>"$RUN_DIR/rpicam.log" &
PIDS+=($!)

echo "[imx500] capturing ${RUN_SECONDS}s..."
sleep "$RUN_SECONDS"

DET=$(grep -c '"mt": 6546' "$RUN_DIR/bus.jsonl" 2>/dev/null || true)
HITS=$(python3 - "$RUN_DIR/bus.jsonl" <<'EOF' 2>/dev/null
import json, sys
n = 0
for line in open(sys.argv[1]):
    try: r = json.loads(line)
    except Exception: continue
    if r.get("mt") == 6546 and (r.get("ms") or {}).get("obs"):
        n += 1
print(n)
EOF
)
echo "[imx500] 6546 frames: $DET, frames carrying detections: ${HITS:-0}"
if [ "${HITS:-0}" -gt 0 ]; then
    echo "[imx500] PASS - real IMX500 detections on the bus"
    grep '"mt": 6546' "$RUN_DIR/bus.jsonl" | grep -v '"obs": \[\]' | head -3
else
    echo "[imx500] FAIL - no detections captured (is anything in view?)"
fi
[ "${KEEP_RUNNING:-0}" = "1" ] && { trap - EXIT; echo "[imx500] left running"; }
