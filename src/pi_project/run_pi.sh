#!/bin/bash
cd /opt/rebot_teleop || exit 1
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/home/HwHiAiUser/.Xauthority}"
exec /opt/piarm/bin/python main.py "$@"