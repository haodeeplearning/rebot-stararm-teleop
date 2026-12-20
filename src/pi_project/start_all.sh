#!/bin/bash
# 一键拉起 reBot 遥操作程序
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"

echo "[1/5] 清理旧实例"
pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 2
rm -f /tmp/rebot_teleop.lock

echo "[2/5] 确保 can0 = 1Mbps"
echo nvidia | sudo -S /sbin/ip link set can0 up type can bitrate 1000000 2>/dev/null
ip -br link show can0

echo "[3/5] 串口"
ls -l /dev/ttyUSB* 2>/dev/null || echo "!! 没有串口设备"

echo "[4/5] 启动"
nohup ./.venv/bin/python main.py > /tmp/app.log 2>&1 &
APP=$!
sleep 9
echo "pid=$APP alive=$(kill -0 $APP 2>/dev/null && echo yes || echo no)"

echo "[5/5] 截图"
ffmpeg -loglevel error -f x11grab -video_size 1280x800 -i :0 -frames:v 1 -y /tmp/front.png
echo "shot $(ls -l /tmp/front.png | awk '{print $5}')"
echo "--- 日志 ---"
tail -8 /tmp/app.log
