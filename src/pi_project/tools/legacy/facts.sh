#!/bin/bash
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
cd "$PROJ" || exit 1
echo "== 系统 =="
. /etc/os-release 2>/dev/null; echo "$PRETTY_NAME"
uname -r
echo "== 主机 =="
hostname -I
echo "== 程序 =="
ps -eo pid,etimes,pcpu,args | grep '[v]env/bin/python main.py' | head -2
echo "== main.py md5 =="
md5sum main.py app/*.py | head -12
echo "== can0 统计 =="
ip -s link show can0 | tail -6
echo "== 串口占用 =="
fuser -v /dev/ttyUSB0 2>&1 | head -3
echo "== 磁盘/内存 =="
free -h | head -2
df -h "$PROJ" | tail -1
