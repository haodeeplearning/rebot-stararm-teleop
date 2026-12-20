"""行程测量：不用工装，用手把每个关节推到两端的机械限位，记录真实可达范围。

用途：厂家没给限位工装时，靠"撞限位"拿到每一轴的实际行程，
再和 URDF 量程对比，反推零点应该设在哪里（或量程该改多少）。

用法：
    env\\python.exe tools\\measure_range.py

步骤：
    1. 机械臂上电，**不要上使能**（未使能时电机是自由的，可以用手推）
    2. 依次把每个关节缓慢推到一端限位，停 1~2 秒，再推到另一端
    3. 按 Ctrl+C 结束，程序打印 min / max / 行程，并给出建议

注意：推的时候慢一点，别硬顶；听到电机"吃力"就松手。
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arm_controller import JOINT_NAMES, LIMITS_DEG, NUM_JOINTS, ArmController  # noqa: E402

RESULT_PATH = Path(__file__).resolve().parent / "range_result.json"


def main() -> int:
    controller = ArmController()
    controller.connect("can0")
    print(f"通道 {controller.channel}，{controller.responding_motors}/6 电机响应")
    if controller.responding_motors < NUM_JOINTS:
        print(controller.connect_warning)
        controller.disconnect()
        return 1

    print("\n请保持未使能状态，用双手缓慢把每个关节推到两端限位。按 Ctrl+C 结束。\n")

    mins = [float("inf")] * NUM_JOINTS
    maxs = [float("-inf")] * NUM_JOINTS
    samples = 0

    try:
        while True:
            positions = controller.get_positions_deg()
            if positions is not None:
                samples += 1
                for i, value in enumerate(positions):
                    mins[i] = min(mins[i], value)
                    maxs[i] = max(maxs[i], value)
                live = "  ".join(f"{JOINT_NAMES[i]}:{positions[i]:+7.2f}" for i in range(NUM_JOINTS))
                print(f"\r{live}  samples={samples}", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n")
    finally:
        controller.disconnect()

    if samples < 10:
        print("采样太少，没拿到有效数据。")
        return 1

    print(f"{'关节':<6}{'最小值':>10}{'最大值':>10}{'实测行程':>12}{'URDF 行程':>12}{'零点建议':>12}")
    result = {}
    for i in range(NUM_JOINTS):
        low, high = LIMITS_DEG[i]
        span = maxs[i] - mins[i]
        urdf_span = high - low
        offset = mins[i] - low  # 把"最小限位"对齐到 URDF 下限所需的零点偏移
        result[JOINT_NAMES[i]] = {
            "min": round(mins[i], 3),
            "max": round(maxs[i], 3),
            "span": round(span, 3),
            "urdf_low": low,
            "urdf_high": high,
            "suggest_zero_offset_deg": round(offset, 3),
        }
        print(
            f"{JOINT_NAMES[i]:<6}{mins[i]:>10.2f}{maxs[i]:>10.2f}"
            f"{span:>12.2f}{urdf_span:>12.2f}{offset:>12.2f}"
        )

    RESULT_PATH.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n结果已保存：{RESULT_PATH}")

    print(
        "\n怎么用这个结果：\n"
        "  • 「实测行程」应接近「URDF 行程」，差很多说明量程配置或方向不对\n"
        "  • 「零点建议」= 把该关节停在最小限位时应该补的偏移量\n"
        "  • 更简单的做法：把关节停在你想当作 0° 的姿态，直接用界面上的「校准零点」\n"
        "  • 校准后如果 UI 的 0° 对应机械限位，就把 LIMITS_DEG 改成一致（如 0~180）"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
