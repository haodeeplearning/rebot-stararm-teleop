"""实测每个关节的真实角度范围。

用法：
    env\\python.exe stararm\\tools\\measure_limits.py
    env\\python.exe stararm\\tools\\measure_limits.py --port COM5

步骤：
    1. 机械臂上电（不要在上位机里使能）
    2. 脚本会先卸力，电机变成自由状态
    3. 用手把每个关节缓慢推到两端的机械限位，每个位置停 1~2 秒
    4. Ctrl+C 结束，打印每个舵机的实测最小/最大角度

把打印出来的值填进 stararm/app/backend.py 的 CHANNELS 即可。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.backend import CHANNELS, StarArmBackend, StarArmError  # noqa: E402

NAMES = {c.servo_id: c.joint for c in CHANNELS}


def main() -> int:
    parser = argparse.ArgumentParser(description="Star Arm 102 关节行程实测")
    parser.add_argument("--port", help="串口，例如 COM5；不填则列出来让你选")
    args = parser.parse_args()

    backend = StarArmBackend()
    port = args.port
    if not port:
        from serial.tools import list_ports

        ports = [p.device for p in list_ports.comports()]
        if not ports:
            print("没有发现串口，请插好 UC-01 再试。")
            return 1
        print("可用串口：")
        for index, name in enumerate(ports):
            print(f"  [{index}] {name}")
        choice = input("选择序号: ").strip()
        port = ports[int(choice)]

    try:
        backend.connect(port)
    except StarArmError as exc:
        print(exc)
        return 1

    print(f"已连接 {port}，正在卸力 ...")
    for channel in CHANNELS:
        try:
            backend._manager.disable_torque(channel.servo_id)
        except Exception:
            pass
    time.sleep(0.3)

    mins = {c.servo_id: float("inf") for c in CHANNELS}
    maxs = {c.servo_id: float("-inf") for c in CHANNELS}
    samples = 0
    print("请用手把每个关节缓慢推到两端限位，Ctrl+C 结束。\n")

    try:
        while True:
            positions = backend.read_positions_deg()
            if positions is not None:
                samples += 1
                for joint, value in positions.items():
                    servo_id = next(c.servo_id for c in CHANNELS if c.joint == joint)
                    mins[servo_id] = min(mins[servo_id], value)
                    maxs[servo_id] = max(maxs[servo_id], value)
                live = "  ".join(
                    f"ID{c.servo_id}:{positions[c.joint]:+7.1f}" for c in CHANNELS
                )
                print(f"\r{live}  samples={samples}", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n")
    finally:
        backend.disconnect()

    if samples < 10:
        print("采样太少，没有有效数据。")
        return 1

    print(f"{'舵机':<8}{'关节':<12}{'实测最小':>10}{'实测最大':>10}{'跨度':>8}")
    result = {}
    for channel in CHANNELS:
        lo = mins[channel.servo_id]
        hi = maxs[channel.servo_id]
        span = hi - lo
        result[channel.joint] = {
            "servo_id": channel.servo_id,
            "min": round(lo, 1),
            "max": round(hi, 1),
            "span": round(span, 1),
        }
        print(f"ID{channel.servo_id:<6}{channel.joint:<12}{lo:>10.1f}{hi:>10.1f}{span:>8.1f}")

    out = Path(__file__).resolve().parent / "limits_measured.json"
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n结果已保存：{out}")
    print("把 min/max 填进 stararm/app/backend.py 的 CHANNELS 即可。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
