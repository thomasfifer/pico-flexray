#!/bin/bash
# Install/update the FlexRay logger service on the Pi. Run from the directory holding the tool files:
#   sudo bash install_pi_logger.sh
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
install -d /opt/flexray-logger
install -m 0644 "$DIR/flexray_usb_logger.py" /opt/flexray-logger/
install -m 0755 "$DIR/flexray_logger_daemon.py" /opt/flexray-logger/
install -m 0644 "$DIR/flexray-logger.service" /etc/systemd/system/
install -d -o pi -g pi /home/pi/frlog
python3 -c "import usb.core, gpiod" || { echo "needs python3-usb and python3-libgpiod"; exit 1; }
systemctl daemon-reload
systemctl enable flexray-logger.service
systemctl restart flexray-logger.service
sleep 2
systemctl --no-pager --lines=5 status flexray-logger.service
