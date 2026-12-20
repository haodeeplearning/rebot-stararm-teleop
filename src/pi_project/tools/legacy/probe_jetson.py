import os
import sys

import paramiko

HOST = "192.168.31.66"
PASSWORD = os.environ.get("JT_PASS", "")
USERS = ["nvidia", "orin", "jetson", "ubuntu", "root"]

PROBE = r"""
echo "== USER =="; whoami; hostname
echo "== OS =="; (head -2 /etc/os-release 2>/dev/null) || uname -a
echo "== ARCH =="; uname -m; uname -r
echo "== PY =="; python3 -V; which python3
echo "== PIP =="; python3 -m pip -V 2>&1 | head -1
echo "== PYSIDE =="; python3 -c "import PySide6; print(PySide6.__version__)" 2>&1 | tail -1
echo "== DISPLAY =="; echo "DISPLAY=[$DISPLAY]"; ls /tmp/.X11-unix 2>/dev/null; ls -d /home/*/Desktop 2>/dev/null
echo "== GL =="; (glxinfo -B 2>/dev/null | head -6) || echo "no glxinfo"
echo "== SERIAL =="; ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo "no serial"
echo "== CAN =="; (ip -br link 2>/dev/null | grep -i can) || echo "no can"
echo "== MEM/DISK =="; free -h | head -2; df -h / | tail -1; nproc
echo "== GPU =="; (nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null) || echo "no nvidia-smi"
"""


def main() -> int:
    if not PASSWORD:
        print("需要 JT_PASS")
        return 1
    for user in USERS:
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                HOST, username=user, password=PASSWORD, timeout=8,
                allow_agent=False, look_for_keys=False,
            )
        except Exception as exc:
            print(f"[{user}] 失败: {type(exc).__name__}: {exc}")
            client.close()
            continue
        print(f"[{user}] 连接成功\n")
        _, out, err = client.exec_command(PROBE, timeout=40)
        print(out.read().decode("utf-8", "ignore"))
        e = err.read().decode("utf-8", "ignore")
        if e.strip():
            print("--- stderr ---", e[:800])

        pub = os.path.expanduser(r"~\.ssh\id_ed25519.pub")
        if os.path.exists(pub):
            key = open(pub, encoding="utf-8").read().strip()
            cmd = (
                "mkdir -p ~/.ssh && touch ~/.ssh/authorized_keys && "
                f"grep -qxF '{key}' ~/.ssh/authorized_keys || echo '{key}' >> ~/.ssh/authorized_keys; "
                "chmod 700 ~/.ssh; chmod 600 ~/.ssh/authorized_keys; echo KEY_OK"
            )
            _, so, _ = client.exec_command(cmd, timeout=15)
            print("key:", so.read().decode().strip())
        client.close()
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
