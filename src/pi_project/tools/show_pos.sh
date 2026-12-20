#!/bin/bash
# 打印日志里「朝正方向」之后的内容
f=${1:-/tmp/range3.log}
awk '/朝正方向/{flag=1} flag' "$f" | head -40
