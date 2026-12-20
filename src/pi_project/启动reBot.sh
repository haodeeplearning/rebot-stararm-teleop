#!/bin/bash
# 启动 reBot 遥操作（可放在任意目录，自动用自己的位置找工程）
cd "$(dirname "$0")" || exit 1

# 如果脚本在桌面、工程在 rebot_teleop/ 子目录，就进子目录
[ -d "rebot_teleop" ] && cd rebot_teleop

export DISPLAY="${DISPLAY:-:0}"
[ -f "$HOME/.Xauthority" ] && export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"

if [ -x ".venv/bin/python" ]; then
    PY=".venv/bin/python"
elif [ -x "/opt/piarm/bin/python" ]; then
    PY="/opt/piarm/bin/python"
else
    PY="python3"
fi

# 默认打开统一界面（上：Star Arm 主臂 / 下：reBot 从臂）
# 需要单独跑旧界面时传参数，例如：./启动reBot.sh --sim-follower
if [ "$#" -eq 0 ]; then
    exec "$PY" unified.py
else
    exec "$PY" main.py "$@"
fi
