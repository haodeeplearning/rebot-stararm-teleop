"""机械臂零点校准（把当前姿态写成电机零位）。

用法：
    env\\python.exe tools\\zero_joints.py            # 只预览当前角度，不写入
    env\\python.exe tools\\zero_joints.py --yes      # 确认把当前姿态设为零点

步骤：
    1. 机械臂上电，但**不要**在软件里上使能（未使能状态电机是自由的）
    2. 把机械臂摆到机械零位（各关节按限位/刻度对齐的那个姿态）
    3. 先不带 --yes 跑一次，看看角度和姿态对不对
    4. 确认无误后加 --yes 写入
    5. 再跑一次不带 --yes，六个角应该都在 0° 附近
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arm_controller import ArmController, JOINT_NAMES  # noqa: E402


def show(controller: ArmController) -> list[float] | None:
    time.sleep(1.0)
    positions = controller.get_positions_deg()
    if positions is None:
        print("读不到角度：检查电源 / CAN 线 / 终端电阻 / 波特率")
        return None
    print("   ".join(f"{JOINT_NAMES[i]}={positions[i]:+.2f}°" for i in range(len(positions))))
    return positions


def main() -> int:
    parser = argparse.ArgumentParser(description="reBot B601-RS 零点校准")
    parser.add_argument("--channel", default="can0", help="CAN 通道，默认 can0")
    parser.add_argument("--yes", action="store_true", help="确认写入零点")
    args = parser.parse_args()

    controller = ArmController()
    controller.connect(args.channel)
    print(f"通道：{controller.channel}，{controller.responding_motors}/6 电机响应")

    if controller.responding_motors < 6:
        print(controller.connect_warning)
        controller.disconnect()
        return 1

    print("\n当前角度：")
    before = show(controller)
    if before is None:
        controller.disconnect()
        return 1

    if not args.yes:
        print("\n只预览，未写入。确认机械臂已在零位后，加 --yes 再跑一次。")
        controller.disconnect()
        return 0

    print("\n写入零点 ...")
    controller.zero_positions()
    print("写入完成，重新读取：")
    after = show(controller)
    controller.disconnect()

    if after is None:
        print("写入后读不到角度，请重新上电再试。")
        return 1

    worst = max(abs(v) for v in after)
    if worst > 5.0:
        print(f"\n警告：写入后仍有角度偏离 0°（最大 {worst:.1f}°），请检查是否有个别电机没写进去。")
        return 2

    print("\n零点已就绪，可以回到界面重新「确认接口」→「上使能」。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
