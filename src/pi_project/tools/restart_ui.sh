#!/bin/bash
# 在桌面上重启统一界面（后台），再用 gnome-screenshot 抓一张
cd ~/Desktop/reBot_Project/rebot_teleop || exit 1
export DISPLAY=:0
export XAUTHORITY=$HOME/.Xauthority

pkill -f 'unified.py' 2>/dev/null
sleep 1.5

setsid nohup ./.venv/bin/python unified.py "$@" > /tmp/app_g.log 2>&1 < /dev/null &
sleep "${WAIT:-9}"

echo "--- 进程 ---"
pgrep -af unified.py | head -2
echo "--- 日志 ---"
tail -8 /tmp/app_g.log
echo "--- 截图 ---"
gnome-screenshot -f /tmp/s_g.png
ls -l /tmp/s_g.png
