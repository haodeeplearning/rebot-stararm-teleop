#!/bin/bash
# Jetson / 香橙派 一键安装依赖
# 用法：bash setup.sh
set -e
cd "$(dirname "$0")"

PY=python3
$PY -V

# 1) 建虚拟环境
if [ ! -d ".venv" ]; then
    $PY -m venv .venv || {
        echo "venv 创建失败，尝试安装 python3-venv"
        sudo apt-get install -y python3-venv
        $PY -m venv .venv
    }
fi
. .venv/bin/activate
python -m pip install --upgrade pip

# 2) 基础依赖
pip install numpy pyserial==3.5 fashionstar-uart-sdk==1.3.12

# 3) PySide6（按 Python 版本选：3.8 最高 6.6.x，3.9+ 用最新）
python - <<'PYEOF'
import subprocess, sys
ver = sys.version_info[:2]
if ver < (3, 9):
    pkg = "PySide6==6.6.3.1"
else:
    pkg = "PySide6"
print("安装", pkg)
subprocess.check_call([sys.executable, "-m", "pip", "install", pkg])
PYEOF

# 4) 串口权限（ttyUSB/ttyACM 给 0666）
if [ "$(id -u)" -eq 0 ]; then
    printf '%s\n' 'KERNEL=="ttyUSB*", MODE="0666"' 'KERNEL=="ttyACM*", MODE="0666"' \
        > /etc/udev/rules.d/99-stararm-serial.rules
    udevadm control --reload-rules || true
    udevadm trigger || true
    echo "已写入 udev 规则"
else
    echo "提示：非 root 运行，串口权限请手动处理（或把用户加入 dialout 组）"
fi

chmod +x 启动reBot.sh 2>/dev/null || true
echo
echo "完成。运行：./启动reBot.sh"
