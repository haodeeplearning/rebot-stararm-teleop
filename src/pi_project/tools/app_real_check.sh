#!/bin/bash
# 真机模式启动 + 自动尝试连接从臂（当前总线上没有电机，应当弹出失败原因）
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"

pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 2
rm -f /tmp/rebot_teleop.lock

nohup ./.venv/bin/python main.py --real --follower > /tmp/app_real.log 2>&1 &
APP=$!
sleep 14
echo "pid=$APP alive=$(kill -0 $APP 2>/dev/null && echo yes || echo no)"
ffmpeg -loglevel error -f x11grab -video_size 1280x800 -i :0 -frames:v 1 -y /tmp/real1.png
echo "shot $(ls -l /tmp/real1.png | awk '{print $5}')"
echo "--- log ---"
tail -12 /tmp/app_real.log
