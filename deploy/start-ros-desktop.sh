#!/usr/bin/env bash
set -e
export DISPLAY="${DISPLAY:-:0.0}"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
systemctl --user import-environment DISPLAY XAUTHORITY DBUS_SESSION_BUS_ADDRESS
xset s off || true
xset -dpms || true
xset s noblank || true
systemctl --user start target-ros.service
