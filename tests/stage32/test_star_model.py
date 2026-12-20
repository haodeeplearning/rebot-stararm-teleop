"""阶段 32 回归：统一界面加载的 Star Arm 3D 模型必须和界面角度约定配套。

背景：`unified.py` 早前指向 FL 版 `stararm102_fl_description.urdf`，而界面角度的
符号（`UI_TO_MODEL`）、连杆配色（`LINK_COLORS`）、`backend.CHANNELS` 的量程全是按
ROS2 版 `star-arm-102.urdf` 标定的。两个模型 FK 实测（tmp/urdf_compare.py）：

    同一组关节角下        link3      link5      link6     link7_left
    J1/J2/J3/J5/J6 转     23.9mm/0°  4~15mm/0°  4~13mm/0°  4~13mm/0°
    J4 转 ±45°            23.9mm/0°  50mm/90°  265mm/90°  160mm/90°
    夹爪转 60°            23.9mm/0°  4.3mm/0°   4.4mm/0°   4.6mm/120°

也就是说：前九根轴的**姿态**画得没错（只差毫米级模型尺寸），错的是 J4 和夹爪——
在 3D 里是镜像的。本测试把「加载哪份 URDF」和「界面符号约定」焊在一起，
防止以后再次被改回去。

纯离线：只解析 URDF + 跑 FK，不碰串口、不碰 CAN。
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("REBOT_NO_GL", "1")

PI = Path(__file__).resolve().parents[2] / "src" / "pi_project"
if not PI.exists():
    PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from starapp.collision import local_boxes  # noqa: E402
from starapp.main_window import CHANNEL_INFO, CHANNELS, UI_TO_MODEL  # noqa: E402
from starapp.mesh import stl_to_obj  # noqa: E402
from starapp.urdf_model import RobotModel  # noqa: E402
from starapp.view3d import LINK_COLORS  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def main() -> int:
    import unified  # noqa: PLC0415  —— 这里才 import，避免测试库拖着 Qt 初始化

    print("1. 加载哪份 URDF")
    star_urdf = Path(unified.STAR_URDF)
    check("STAR_URDF 存在", star_urdf.exists(), str(star_urdf))
    check("是 ROS2 版 star-arm-102.urdf", star_urdf.name == "star-arm-102.urdf", star_urdf.name)
    check("在 assets/ros2/urdf 下", star_urdf.parent.name == "urdf" and star_urdf.parent.parent.name == "ros2",
          str(star_urdf.parent))
    fl = star_urdf.parent.parent.parent / "urdf" / "stararm102_fl_description.urdf"
    check("FL 版文件仍在仓库里但没被使用", fl.exists() and Path(unified.STAR_URDF) != fl, str(fl.name))

    print("\n2. 模型能正常加载")
    model = RobotModel.from_urdf(star_urdf)
    movable = model.movable_joints()
    check("可动关节 7 个", len(movable) == 7, str(len(movable)))
    names = [j.name for j in movable]
    check("关节名是 joint1..joint6 + joint7_left",
          names == ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7_left"],
          str(names))

    print("\n3. 关节轴方向与界面符号配套（换回 FL 版会在这里挂）")
    # ROS2 模型六轴关节轴一律 -z，界面**不需要**任何取反。
    # 规律 R(+z, θ) = R(-z, -θ)：所以「FL 模型 + 取反」≡「ROS2 模型 + 不取反」。
    # 换模型时如果忘了去掉这两处 -1，J4 和夹爪就会在 3D 里变成镜像（实测差 90°）。
    for joint in ("joint4", "joint7_left"):
        axis_z = float(model.joints[joint].axis[2])
        check(f"{joint} 关节轴 z<0（ROS2 约定）", axis_z < 0, f"axis.z={axis_z:+.0f}")
        check(f"{joint} 界面不取反（否则镜像 90°）", joint not in UI_TO_MODEL,
              str(UI_TO_MODEL.get(joint, "未取反")))
    # 其余五根轴两份模型一致（都是 -z），符号必须是 +1
    for joint in ("joint1", "joint2", "joint3", "joint5", "joint6"):
        check(f"{joint} 关节轴 z<0", float(model.joints[joint].axis[2]) < 0,
              f"axis.z={float(model.joints[joint].axis[2]):+.0f}")
        check(f"{joint} 界面不取反", UI_TO_MODEL.get(joint, (0.0, 1.0))[1] == 1.0,
              str(UI_TO_MODEL.get(joint)))

    print("\n4. 量程零点与 CHANNELS 的假设一致")
    j2 = model.joints["joint2"]
    j3 = model.joints["joint3"]
    check("J2 下限 = 0（0° 在量程边界上）", abs(j2.lower_deg) < 0.5, f"{j2.lower_deg:+.2f}")
    check("J2 上限 ≈ +180", abs(j2.upper_deg - 180.0) < 1.0, f"{j2.upper_deg:+.2f}")
    check("J3 上限 = 0（0° 在量程边界上）", abs(j3.upper_deg) < 0.5, f"{j3.upper_deg:+.2f}")
    check("J3 下限 ≈ -180", abs(j3.lower_deg + 180.0) < 1.0, f"{j3.lower_deg:+.2f}")

    print("\n5. 网格齐备（缺一个 3D 里就是灰盒子）")
    by_name = {j: model.joints[j] for j in names}
    check("base_link 有网格", model.links["base_link"].mesh is not None)
    for joint in names:
        child = by_name[joint].child
        link = model.links[child]
        check(f"{joint} → {child} 有网格", link.mesh is not None)
        if link.mesh is not None:
            obj = stl_to_obj(link.mesh)
            check(f"{child} OBJ 缓存可用", obj.exists() and obj.stat().st_size > 0, obj.name)
    without = [name for name, link in model.links.items() if link.mesh is None]
    check("只有 world 没有网格", without == ["world"], str(without))

    print("\n6. 界面的名字表都能在模型里找到（否则静默退化成灰/找不到框）")
    for joint, _ in CHANNEL_INFO:
        check(f"CHANNEL {joint} 存在于模型", joint in model.joints)
    for joint in UI_TO_MODEL:
        check(f"UI_TO_MODEL {joint} 存在于模型", joint in model.joints)
    for name in LINK_COLORS:
        check(f"LINK_COLORS {name} 存在于模型", name in model.links)

    print("\n7. 碰撞包围盒（3D 红色/挡墙判断依赖它）")
    boxes = local_boxes(model)
    check("包围盒数量 = 9（不含 world）", len(boxes) == 9, str(sorted(boxes)))
    check("base_link 有包围盒", "base_link" in boxes)
    check("link6 有包围盒", "link6" in boxes)

    print("\n8. FK 可用，且 J4 确实带方向（不是死轴）")
    zero = {j: 0.0 for j in names}
    t0 = model.forward_kinematics(zero)
    for joint, sign in (("joint4", 1.0), ("joint4", -1.0)):
        angles = dict(zero)
        angles[joint] = math.radians(45.0 * sign)
        t1 = model.forward_kinematics(angles)
        d = float(((t1["link6"][:3, 3] - t0["link6"][:3, 3]) ** 2).sum() ** 0.5) * 1000.0
        check(f"J4={45.0 * sign:+.0f}° 时末端移动 > 50mm", d > 50.0, f"{d:.1f} mm")
    angles = dict(zero)
    for joint in names[:6]:
        angles[joint] = math.radians(15.0)
    t_all = model.forward_kinematics(angles)
    d_all = float(((t_all["link7_left"][:3, 3] - t0["link7_left"][:3, 3]) ** 2).sum() ** 0.5) * 1000.0
    check("六轴同时动，夹爪跟随移动 > 100mm", d_all > 100.0, f"{d_all:.1f} mm")

    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        return 1
    print("star_model OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
