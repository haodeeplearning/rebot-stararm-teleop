#!/bin/bash
# 采样 3 秒 can0/can1 的报文，按 CAN ID 统计，看有没有 ID 7
CH=${1:-can0}
echo "=== $CH 上 3 秒内的报文 ID 分布 ==="
timeout 3 candump -t d "$CH" 2>/dev/null \
  | sed -E 's/.* ([0-9A-Fa-f]+)#.*/\1/' \
  | sort | uniq -c | sort -rn | head -25

echo
echo "=== 有没有 0x07 的帧 ==="
timeout 2 candump -t d "$CH" 2>/dev/null | grep -c ' 07#' || true
echo "（0 表示夹爪电机这 2 秒内一句话都没说）"
