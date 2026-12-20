import os
import sys

import paramiko

HOST = "192.168.31.57"
PASSWORD = os.environ.get("PI_PASS", "")
USERS = ["orangepi", "root", "pi", "ubuntu", "odroid"]

PROBE = r"""
echo "== OS =="; (cat /etc/os-release 2>/dev/null | head -2) || uname -a
echo "== ARCH =="; uname -m; uname -r
echo "== USER =="; whoami; id -un
echo "== PYTHON =="; python3 -V; which python3
echo "== PIP =="; python3 -m pip -V 2>&1 | head -1
echo "== PYSIDE =="; python3 -c "import PySide6; print('PySide6', PySide6.__version__)" 2>&1 | tail -1
echo "== DISPLAY =="; echo "DISPLAY=[$DISPLAY] WAYLAND=[$WAYLAND_DISPLAY]"; ls /tmp/.X11-unix 2>/dev/null
echo "== GL =="; (glxinfo -B 2>/dev/null | head -6) || echo "no glxinfo"
echo "== EGL =="; (eglinfo 2>/dev/null | head -6) || echo "no eglinfo"
echo "== SERIAL =="; ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo "no serial"
echo "== CAN =="; (ip -br link 2>/dev/null | grep -i can) || echo "no can"
echo "== USB =="; lsusb 2>/dev/null | head -10
echo "== MEM/CPU =="; free -h | head -2; nproc
echo "== DISK =="; df -h / | tail -1
"""

def main() -> int:
    if not PASSWORD:
        print("请设置环境变量 PI_PASS")
        return 1
    for user in USERS:
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                HOST, username=user, password=PASSWORD, timeout=8, allow_agent=False, look_for_keys=False
            )
        except Exception as exc:
            print(f"[{user}] 连接失败: {type(exc).__name__}: {exc}")
            client.close()
            continue

        print(f"[{user}] 连接成功\n")
        _, stdout, stderr = client.exec_command(PROBE, timeout=30)
        out = stdout.read().decode("utf-8", "ignore")
        err = stderr.read().decode("utf-8", "ignore")
        print(out)
        if err.strip():
            print("--- stderr ---")
            print(err[:1000])

        # 安装公钥，方便后续免密
        pub_path = os.path.expanduser(r"~\.ssh\id_ed25519.pub")
        if os.path.exists(pub_path):
            pub = open(pub_path, encoding="utf-8").read().strip()
            cmd = (
                "mkdir -p ~/.ssh && touch ~/.ssh/authorized_keys && "
                f"grep -qxF '{pub}' ~/.ssh/authorized_keys || echo '{pub}' >> ~/.ssh/authorized_keys; "
                "chmod 700 ~/.ssh; chmod 600 ~/.ssh/authorized_keys; echo KEY_INSTALLED"
            )
            _, so, se = client.exec_command(cmd, timeout=15)
            print("key:", so.read().decode().strip(), se.read().decode().strip())
        client.close()
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
