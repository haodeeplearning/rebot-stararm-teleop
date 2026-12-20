#!/bin/bash
# CAN 流量活跃度：统计 2 秒内每个接口的收发帧数与报文 ID
for n in $(ls /sys/class/net | grep '^can'); do
    a=$(cat /sys/class/net/$n/statistics/tx_packets)
    b=$(cat /sys/class/net/$n/statistics/rx_packets)
    echo "$n start tx=$a rx=$b"
done
sleep 2
echo "--- 2 秒后 ---"
for n in $(ls /sys/class/net | grep '^can'); do
    a=$(cat /sys/class/net/$n/statistics/tx_packets)
    b=$(cat /sys/class/net/$n/statistics/rx_packets)
    echo "$n end   tx=$a rx=$b"
done

echo
echo "=== can0 报文 ID 分布（3 秒）==="
timeout 3 candump -t d can0 2>&1 | head -5
echo "...(前 5 行)"
timeout 3 candump can0 2>/dev/null | sed -E 's/^ *can0 +//' | cut -d'#' -f1 | cut -d' ' -f1 | sort | uniq -c | sort -rn | head -15

echo
echo "=== 是否出现 0x07 ==="
if timeout 2 candump can0 2>/dev/null | grep -qE ' (07|007)#'; then
    echo "有 ID 7 的帧"
else
    echo "2 秒内没有 ID 7 的帧"
fi
