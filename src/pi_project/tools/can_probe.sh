#!/bin/bash
# CAN 总线是否有人应答：发一帧，看 TX 计数和 ACK 错误
CH=${1:-can0}
echo "=== $CH 计数器 ==="
a=$(cat /sys/class/net/$CH/statistics/tx_packets)
b=$(cat /sys/class/net/$CH/statistics/rx_packets)
echo "before tx=$a rx=$b"

echo
echo "=== 发一帧 7FD#00（RobStride 查询帧）==="
timeout 3 cansend $CH 7FD#00 2>&1
sleep 0.5

c=$(cat /sys/class/net/$CH/statistics/tx_packets)
d=$(cat /sys/class/net/$CH/statistics/rx_packets)
echo "after  tx=$c rx=$d   delta tx=$((c-a)) rx=$((d-b))"
echo "（tx 不涨 = 帧根本没发出去；rx 不涨 = 没有节点 ACK 应答）"

echo
echo "=== 接口错误状态 ==="
ip -details link show $CH | grep -E 'can state|berr-counter|bus-off|restart-ms'

echo
echo "=== 透传监听 3 秒 ==="
timeout 3 candump -t d $CH | head -5
echo "（空 = 3 秒内总线上没有任何报文）"
