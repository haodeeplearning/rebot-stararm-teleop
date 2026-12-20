#!/bin/bash
# 真机模式待机启动：只连主臂，不自动连从臂（等用户上电后点“连接并上使能”）
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"

pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 2
rm -f /tmp/rebot_teleop.lock

echo nvidia | sudo -S -p '' /sbin/ip link set can0 up type can bitrate 1000000 restart-ms 100 2>/dev/null

nohup ./.venv/bin/python main.py --real > /tmp/app.log 2>&1 &
APP=$!
sleep 12
echo "pid=$APP alive=$(kill -0 $APP 2>/dev/null && echo yes || echo no)"
ffmpeg -loglevel error -f x11grab -video_size 1280x800 -i :0 -frames:v 1 -y /tmp/real_idle.png
echo "shot $(ls -l /tmp/real_idle.png | awk '{print $5}')"
tail -4 /tmp/app.log
