#!/bin/bash
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"

pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 2
rm -f /tmp/rebot_teleop.lock

nohup ./.venv/bin/python main.py --sim-follower > /tmp/app.log 2>&1 &
APP=$!
sleep 10
echo "pid=$APP alive=$(kill -0 $APP 2>/dev/null && echo yes || echo no)"
ffmpeg -loglevel error -f x11grab -video_size 1280x800 -i :0 -frames:v 1 -y /tmp/up2.png
echo "shot $(ls -l /tmp/up2.png | awk '{print $5}')"
tail -6 /tmp/app.log
