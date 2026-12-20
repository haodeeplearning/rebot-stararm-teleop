"""当前版本自检：URDF 限位 / 挡墙位置 / 角度展开 / 夹爪钳制（不依赖 Qt）。"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from app.collision import GROUND_Z, collision_state, local_boxes  # noqa: E402
from app.mapper import FOLLOWER_LIMITS, JOINTS, Mapper  # noqa: E402
from app.model import Model  # noqa: E402

URDF = ROOT / "assets" / "rebot_rs" / "urdf" / "ReBot_Arm_RS.urdf"

results: list[tuple[bool, str]] = []


def check(ok: bool, text: str) -> None:
    results.append((ok, text))


def pose_deg(values: dict[str, float]) -> dict[str, float]:
    pose = {joint: math.radians(values[joint]) for joint in JOINTS}
    pose["gripper_joint1"] = 0.02
    pose["gripper_joint2"] = 0.02
    return pose


def main() -> int:
    model = Model.from_urdf(URDF)
    boxes = local_boxes(model)
    movable = model.movable_joints()
    print(f"URDF 关节: {[j.name for j in movable]}")
    print(f"包围盒: {len(boxes)} 个 -> {sorted(boxes)}")
    print(f"GROUND_Z = {GROUND_Z * 1000:.1f} mm\n")

    # A. URDF 限位 vs mapper 里的从臂限位
    urdf_limits = [(j.lower, j.upper) for j in movable[:6]]
    print("A. 限位一致性")
    for i, joint in enumerate(JOINTS):
        lo, hi = urdf_limits[i]
        lo_d, hi_d = math.degrees(lo), math.degrees(hi)
        flo, fhi = FOLLOWER_LIMITS[joint]
        ok = abs(lo_d - flo) < 0.6 and abs(hi_d - fhi) < 0.6
        check(ok, f"{joint} URDF [{lo_d:+.2f}, {hi_d:+.2f}] vs 配置 [{flo:+.2f}, {fhi:+.2f}]")
        print(f"   {joint}: URDF [{lo_d:+.2f}, {hi_d:+.2f}]  配置 [{flo:+.2f}, {fhi:+.2f}]  {'OK' if ok else '不一致'}")

    # B. 零位姿态
    zero = {joint: 0.0 for joint in JOINTS}
    pairs, depth, ground, gdepth = collision_state(model, model.forward_kinematics(pose_deg(zero)), boxes, 2)
    print(f"\nB. 零位：碰撞 {pairs or '无'}  触地 {ground or '无'}")
    check(not pairs, f"零位无碰撞（实际 {pairs}）")
    print(f"   零位触地: {ground or '无'}")

    # C. 逐轴挡墙（从零位起，碰撞对/触地集合不再增加即为墙）
    print("\nC. 逐轴挡墙位置（零位出发）")
    base_pairs = {tuple(sorted(p)) for p in pairs}
    base_ground = set(ground)

    def free(values: dict[str, float]) -> bool:
        p, _, g, _ = collision_state(model, model.forward_kinematics(pose_deg(values)), boxes, 2)
        return {tuple(sorted(x)) for x in p} <= base_pairs and set(g) <= base_ground

    walls: dict[tuple[str, int], float] = {}
    for joint in JOINTS:
        lo, hi = FOLLOWER_LIMITS[joint]
        detail = {}
        for direction in (+1, -1):
            far = hi if direction > 0 else lo
            if free({**zero, joint: far}):
                walls[(joint, direction)] = far
                detail[direction] = "无限位"
                continue
            good, bad = 0.0, far
            for _ in range(9):
                mid = (good + bad) / 2
                if free({**zero, joint: mid}):
                    good = mid
                else:
                    bad = mid
            walls[(joint, direction)] = good
            p, _, g, _ = collision_state(
                model, model.forward_kinematics(pose_deg({**zero, joint: good + direction * 0.5})), boxes, 2
            )
            extra_pairs = [x for x in p if tuple(sorted(x)) not in base_pairs]
            extra_ground = [x for x in g if x not in base_ground]
            parts = []
            if extra_pairs:
                parts.append("碰 " + "、".join("+".join(x) for x in extra_pairs))
            if extra_ground:
                parts.append("触地 " + "、".join(extra_ground))
            detail[direction] = "；".join(parts) or "未知"
        print(
            f"   {joint}: 正向挡墙 {walls[(joint, 1)]:+.1f}°（上限 {hi:+.1f}）[{detail[1]}]   "
            f"负向挡墙 {walls[(joint, -1)]:+.1f}°（下限 {lo:+.1f}）[{detail[-1]}]"
        )

    # D. 角度展开：主臂从 100° 一路拖到 185°，从臂应连续跟随，不能折回另一端
    print("\nD. 主臂过 180° 不折返")
    mapper = Mapper()
    leader = {joint: 0.0 for joint in JOINTS}
    leader["joint7_left"] = 0.0
    leader["joint2"] = 100.0
    start = dict(zero)
    start["joint2"] = 60.0
    mapper.engage(leader, start)
    seen = []
    for value in (100.0, 140.0, 179.0, 181.0, 185.0):
        leader["joint2"] = value
        out = mapper.step(leader, 1.0)  # dt=1s，max_speed 220°/s，足够跟上
        seen.append(out["joint2"])
    print(f"   主臂 joint2: 100/140/179/181/185   从臂: {[round(v, 2) for v in seen]}")
    check(seen[-1] > 100.0, "主臂 185° 时从臂继续正向走（没有跳回 0/负值）")
    check(all(b > a for a, b in zip(seen, seen[1:])), "从臂目标单调增加")
    check(abs(seen[-1] - 145.0) < 1.0, f"185° 时从臂应为 145°（实际 {seen[-1]:.2f}）")

    # E. 夹爪钳制（期望值从 mapper 的常量算，别写死）
    print("\nE. 夹爪映射")
    from app.mapper import GRIPPER_MAX_M, LEADER_GRIPPER_RANGE

    lo, hi = LEADER_GRIPPER_RANGE
    max_mm = GRIPPER_MAX_M * 1000
    values = []
    for angle in (0.0, 45.0, 90.0, 120.0):
        leader["joint7_left"] = angle
        out = mapper.step(leader, 1.0)
        values.append(out["gripper"])
    print(f"   主臂 0/45/90/120° -> 夹爪 {[round(v * 1000, 1) for v in values]} mm"
          f"（量程 {lo:.1f}~{hi:.1f}° → 0~{max_mm:.1f}mm）")

    def expected(angle: float) -> float:
        fraction = max(0.0, min(1.0, (angle - lo) / (hi - lo)))
        return fraction * GRIPPER_MAX_M

    check(abs(values[0]) < 1e-6, "夹爪 0°→0mm")
    check(abs(values[1] - expected(45.0)) < 1e-3,
          f"夹爪 45°→{expected(45.0) * 1000:.1f}mm（实际 {values[1] * 1000:.1f}）")
    check(abs(values[-1] - GRIPPER_MAX_M) < 1e-6,
          f"主臂超过行程上限时夹爪钉在最大开口 {max_mm:.1f}mm")
    check(all(v <= GRIPPER_MAX_M + 1e-9 for v in values), "夹爪不超过最大开口")

    print("\n==== 结果 ====")
    failed = [text for ok, text in results if not ok]
    for ok, text in results:
        print(f"[{'PASS' if ok else 'FAIL'}] {text}")
    print(f"\n{len(results) - len(failed)}/{len(results)} 通过")
    return 0 if not failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
