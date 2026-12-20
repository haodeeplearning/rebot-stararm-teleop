#!/bin/bash
# reBot CAN 总线自检：链路状态 -> 复位 -> 听 2 秒 -> 读 6 个电机反馈（不使能）
PROJ="$HOME/Desktop/reBot_Project/rebot_teleop"
PW="${REBOT_SUDO_PW:-nvidia}"

echo "==== 1. 接口状态 ===="
ip -details link show can0 2>/dev/null | head -5 || echo "!! 没有 can0"

echo
echo "==== 2. 复位到 1Mbps（bus-off 自动恢复 100ms）===="
echo "$PW" | sudo -S -p '' ip link set can0 down 2>/dev/null
echo "$PW" | sudo -S -p '' ip link set can0 up type can bitrate 1000000 restart-ms 100 2>/dev/null
ip -details link show can0 | sed -n '1p;3p'

echo
echo "==== 3. 听 2 秒总线 ===="
timeout 2 candump -T 1000 can0 2>&1 | head -10
echo "(电机没收到指令前不会主动发报文，空旷是正常的)"

echo
echo "==== 4. 读电机反馈（只读，不使能、不动）===="
cd "$PROJ" 2>/dev/null || { echo "!! 找不到 $PROJ"; exit 1; }
if [ ! -f tools/probe_can.py ]; then
  echo "!! 缺少 tools/probe_can.py"
  exit 1
fi
./.venv/bin/python tools/probe_can.py can0

echo
echo "==== 5. 计数器 ===="
ip -s -d link show can0 | grep -E 'can state|RX:|TX:|^ +[0-9]' | head -8
echo
echo "TX packets 一直是 0 且电机无应答 => 总线上没有节点确认："
echo "  • reBot 48V 电源没上电 / 急停没解锁"
echo "  • CAN_H、CAN_L 接反或没接 / GND 没接"
echo "  • 缺 120Ω 终端电阻（两端各一个）"
echo "  • 电机 ID 不是 1~6，或波特率不是 1Mbps"
