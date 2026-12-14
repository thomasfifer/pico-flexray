#!/bin/bash
# Update the harness box firmware over CAN-FD from the comma 4. Run on the comma, with the car parked.
#
# From a PC with this repo (build first: ninja -C build-xiao):
#   ssh comma@<comma-ip> mkdir -p /data/harness_box
#   scp build-xiao/pico_flexray.bin tools/harness_box.py tools/harness_box_protocol.py tools/comma_box_ota.sh \
#       comma@<comma-ip>:/data/harness_box/
#   ssh comma@<comma-ip> bash /data/harness_box/comma_box_ota.sh /data/harness_box/pico_flexray.bin 0.2.0
#
# The version must be the image's CMake project(VERSION), and higher than the running one: the RP2350 bootrom
# picks the A/B partition with the higher version. The script:
#   1. refuses while openpilot is onroad (set FORCE=1 to override, e.g. parked with the car on),
#   2. stops openpilot so the panda is free (openpilot is restarted on exit, whatever happens),
#   3. streams the image (tools/harness_box.py ota): the box drops to bypass, writes the other partition, checks
#      SHA-256 and reboots into it; the new image confirms itself only after hearing this comma, or the bootrom
#      rolls back to the old one,
#   4. sends ENTER_MITM (any non-power-on reset leaves the box in bypass) and prints the box status.
set -u

IMAGE=${1:-}
VERSION=${2:-}
if [ -z "$IMAGE" ] || [ -z "$VERSION" ]; then
  echo "usage: $0 IMAGE.bin X.Y.Z"
  exit 2
fi
if [ ! -f "$IMAGE" ]; then
  echo "no such image: $IMAGE"
  exit 2
fi

DIR="$(cd "$(dirname "$0")" && pwd)"
OP=/data/openpilot
PY=/usr/local/venv/bin/python
[ -x "$PY" ] || PY=python3

# Onroad = openpilot's deviceState.started (this StarPilot has no IsOnroad param). If openpilot isn't
# running there is no deviceState, which counts as offroad.
is_onroad() {
  PYTHONPATH="$OP" "$PY" - 2>/dev/null <<'PYEOF'
import sys, time
import openpilot.cereal.messaging as messaging
sm = messaging.SubMaster(['deviceState'])
end = time.monotonic() + 3
while not sm.updated['deviceState'] and time.monotonic() < end:
  sm.update(100)
sys.exit(0 if sm.updated['deviceState'] and sm['deviceState'].started else 1)
PYEOF
}

if [ "${FORCE:-0}" != "1" ] && is_onroad; then
  echo "openpilot is onroad: park and turn the car off first (or FORCE=1 if the car is parked with the engine on)"
  exit 1
fi

restart_openpilot() {
  echo "restarting openpilot"
  sudo systemctl start comma
}
trap restart_openpilot EXIT

echo "stopping openpilot to free the panda"
sudo systemctl stop comma
sleep 4
pkill -f pandad || true
sleep 1

export PYTHONPATH="$OP:$OP/opendbc_repo"
box() { "$PY" "$DIR/harness_box.py" --obd auto "$@" 2>&1 | grep -v "Warning"; return "${PIPESTATUS[0]}"; }

box ota "$IMAGE" --version "$VERSION"
rc=$?
if [ $rc -ne 0 ]; then
  echo "OTA FAILED (rc $rc). The box keeps (or rolls back to) its previous firmware."
fi
box mitm || echo "ENTER_MITM failed: the box stays in bypass, which is safe; it re-arms on its own once the car sleeps"
box status
exit $rc
