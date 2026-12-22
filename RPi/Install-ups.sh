#!/bin/sh
set -eu

if [ "$(id -u)" -ne 0 ]; then
  echo "Run as root: sudo sh $0" >&2
  exit 1
fi

SCRIPT_DIR=$(CDPATH= cd "$(dirname "$0")" && pwd)

if [ ! -f /etc/ups-daemon.conf ]; then
  install -m 0644 "$SCRIPT_DIR/config/ups-daemon.conf" /etc/ups-daemon.conf
fi

if [ ! -f /etc/ups-pre-shutdown.sh ]; then
  install -m 0755 "$SCRIPT_DIR/config/ups-pre-shutdown.sh" /etc/ups-pre-shutdown.sh
fi

install -D -m 0755 "$SCRIPT_DIR/src/ups-daemon.py" /usr/local/bin/ups-daemon.py
install -D -m 0755 "$SCRIPT_DIR/deploy/ups-ack" /usr/lib/systemd/system-shutdown/ups-ack
install -D -m 0644 "$SCRIPT_DIR/deploy/ups-daemon.service" /etc/systemd/system/ups-daemon.service

systemctl daemon-reload
systemctl enable --now ups-daemon.service
echo "Installed. Check status with: systemctl status ups-daemon.service"

