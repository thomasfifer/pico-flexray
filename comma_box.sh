#!/bin/bash
# Run a tools/harness_box.py command on the comma 4 (status, inventory, sniff, mitm, ...), car parked.
# openpilot is stopped for the duration so the panda is free, and restarted afterwards.
#   bash /data/harness_box/comma_box.sh status
#   bash /data/harness_box/comma_box.sh inventory
set -u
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
  echo "openpilot is onroad: park first (FORCE=1 to override)"
  exit 1
fi
trap 'echo "restarting openpilot"; sudo systemctl start comma' EXIT
sudo systemctl stop comma
sleep 4
pkill -f pandad || true
sleep 1
export PYTHONPATH="$OP:$OP/opendbc_repo"
"$PY" "$DIR/harness_box.py" --obd auto "$@" 2>&1 | grep -v "Warning"
exit "${PIPESTATUS[0]}"
