#!/bin/bash
# 夹爪链路诊断：主臂夹爪用 1Hz 正弦替代，记录 leader/target/cmd 并抓图
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
export DISPLAY=:0
export XAUTHORITY="$HOME/.Xauthority"

pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 2
rm -f /tmp/rebot_teleop.lock /tmp/grip.log /tmp/grip_*.png

REBOT_GRIPPER_TEST=1 REBOT_GRIPPER_LOG=/tmp/grip.log REBOT_GL_DEBUG=1 \
  nohup ./.venv/bin/python main.py --sim-follower > /tmp/app.log 2>&1 &
APP=$!
sleep 6
for i in 1 2 3 4 5 6; do
  ffmpeg -loglevel error -f x11grab -video_size 1280x800 -i :0 -frames:v 1 -y "/tmp/grip_$i.png"
  sleep 0.15
done
sleep 2
pkill -9 -f 'venv/bin/python main.py' 2>/dev/null
sleep 1
echo "pid=$APP shots=$(ls /tmp/grip_*.png | wc -l) log=$(wc -l < /tmp/grip.log) lines"
grep -c 'GL.*fps' /tmp/app.log
tail -4 /tmp/app.log
