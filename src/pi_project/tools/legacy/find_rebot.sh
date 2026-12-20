#!/bin/bash
echo "== 查找 reBot 相关源码/配置 =="
find /home/nvidia -maxdepth 6 \( -iname "*rebot*" -o -iname "rebotarm*" \) 2>/dev/null | grep -v -E "rebot_teleop/(\.venv|assets)" | head -30
echo "== 工作区 =="
ls -d /home/nvidia/*/ 2>/dev/null | head -20
echo "== ros2 工作区 =="
find /home/nvidia -maxdepth 4 -type d \( -name "src" -o -name "install" \) 2>/dev/null | head -10
