#!/bin/bash
echo "== 时间/负载 =="
date
uptime
echo "== 串口设备 =="
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo "无串口设备"
echo "== USB(CH340) =="
lsusb | grep -i -E '1a86|ch340|ch341' || echo "未发现 CH340"
echo "== CAN =="
ip -br link show can0 2>/dev/null || echo "无 can0"
echo "== 运行中的程序 =="
ps -eo pid,etimes,pcpu,args | grep -E '[m]ain.py|[p]ython' | head -8
echo "== 日志尾部 =="
tail -5 /tmp/app.log 2>/dev/null || echo "无 /tmp/app.log"
