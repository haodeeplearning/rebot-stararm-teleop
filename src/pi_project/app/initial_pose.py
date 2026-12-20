"""「初始位置」共用文件：Star Arm 的出厂刻度 + reBot 的同一姿态。

一台臂只有一把「刻度尺」：
  * Star Arm 记的是**舵机出厂角**（单圈 ±180°，不改零点、不做软件偏移）；
  * reBot 记的是**同一姿态**下的关节角（度）+ 夹爪开口（mm）。

单臂控制和主从跟随读写的是同一个 initial_pose.json：在单臂控制页设置，
主从跟随页立刻能用；在主从跟随页设置，单臂控制页也会跟着变。

文件格式（v2）：

    {
      "version": 2,
      "scale": "servo_raw_deg",
      "time": "2026-12-03 19:20:00",
      "note": "...",
      "angles":   {"joint1": 30.0, ..., "joint7_left": 12.3},
      "follower": {"joint1": 30.0, ..., "joint6": -45.0, "gripper": 40.0}
    }

`follower` 缺省时（例如只在单臂控制页设置过），按同一套映射
（方向 sign + 限位 + 夹爪行程）从 `angles` 现算，不会出现「两个页面两个姿态」。
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

SRC = Path(__file__).resolve().parents[2]          # .../src
PI = Path(__file__).resolve().parents[1]           # .../src/pi_project
STAR = SRC / "stararm"

VERSION = 2
SCALE = "servo_raw_deg"
STAR_JOINTS = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7_left",
)
FOLLOWER_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
JOINTS = STAR_JOINTS          # 兼容旧名字

DEFAULT_NOTE = (
    "初始位置：angles=Star Arm 七轴（舵机出厂刻度 ±180°）；"
    "follower=reBot 同一姿态（度，gripper 是 mm）；"
    "单臂控制页和主从跟随页共用这一份文件"
)


def default_path() -> Path:
    """共用文件的位置：优先 src/stararm/config（和单臂控制页一致）。

    注意判断的是 `stararm/` 本身，不是 `stararm/app`：板子上部署的
    `reBot_Project/stararm/` 只有 assets + config（没有 app），但初始位置
    仍然要和单臂页/统一界面里的面板落在同一个文件。
    """
    if STAR.is_dir():
        return STAR / "config" / "initial_pose.json"
    return PI / "config" / "initial_pose.json"


def _num(value, digits: int = 2) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return round(number, digits)


def _clean_angle(value) -> float | None:
    number = _num(value, 1)
    if number is None or abs(number) > 720.0:
        return None
    return 0.0 if number == 0.0 else number


def derive_follower(
    angles: dict[str, float],
    sign: dict[str, float],
    limits: list[tuple[float, float]],
    gripper_max_mm: float,
    leader_gripper: tuple[float, float] = (0.0, 112.7),
) -> dict[str, float]:
    """主臂此刻的姿态 → reBot 的同一姿态（方向对齐、按限位夹紧、夹爪按行程比例）。"""
    pose: dict[str, float] = {}
    for index, joint in enumerate(FOLLOWER_JOINTS):
        lo, hi = limits[index]
        raw = float(sign.get(joint, 1.0)) * float(angles.get(joint, 0.0))
        pose[joint] = round(max(lo, min(hi, raw)), 2)
    lo, hi = leader_gripper
    angle = float(angles.get("joint7_left", lo))
    span = hi - lo
    fraction = 0.0 if span <= 0 else max(0.0, min(1.0, (angle - lo) / span))
    pose["gripper"] = round(fraction * float(gripper_max_mm), 1)
    return pose


def load(path: Path | str | None = None) -> dict:
    """读共用文件，返回规范化的文档（文件坏了也只是空文档，不抛异常）。"""
    target = Path(path) if path is not None else default_path()
    document = {
        "path": target,
        "angles": None,
        "follower": None,
        "time": "",
        "note": "",
        "ok": False,
    }
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return document
    if not isinstance(data, dict):
        return document

    raw_angles = data.get("angles")
    if not isinstance(raw_angles, dict):
        # 更老的文件：整个 dict 就是角度表
        raw_angles = data
    angles: dict[str, float] = {}
    for joint in STAR_JOINTS:
        value = _clean_angle(raw_angles.get(joint))
        if value is not None:
            angles[joint] = value
    if len(angles) >= 6:
        # 老文件可能没有夹爪那一路，补 0 不算坏
        angles.setdefault("joint7_left", 0.0)
        document["angles"] = angles

    block = data.get("follower")
    if isinstance(block, dict) and block:
        follower: dict[str, float] = {}
        for joint in FOLLOWER_JOINTS:
            value = _num(block.get(joint), 2)
            if value is not None:
                follower[joint] = value
        grip = _num(block.get("gripper"), 1)
        if len(follower) >= 6 and grip is not None:
            follower["gripper"] = grip
            document["follower"] = follower

    document["time"] = str(data.get("time", "") or "")
    document["note"] = str(data.get("note", "") or "")
    document["ok"] = document["angles"] is not None
    return document


def save(
    path: Path | str | None,
    angles: dict[str, float],
    follower: dict[str, float] | None = None,
    note: str = "",
) -> dict:
    """写共用文件：angles 一定有，follower 给就给（不给时文件里不留旧姿态）。"""
    target = Path(path) if path is not None else default_path()
    payload: dict = {
        "version": VERSION,
        "scale": SCALE,
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "note": note or DEFAULT_NOTE,
        "angles": {
            joint: _clean_angle(angles.get(joint, 0.0)) or 0.0
            for joint in STAR_JOINTS
        },
    }
    if follower:
        payload["follower"] = {
            joint: float(follower.get(joint, 0.0)) for joint in FOLLOWER_JOINTS
        }
        payload["follower"]["gripper"] = float(follower.get("gripper", 0.0))
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return payload


def migrate_if_needed(path: Path | str | None, legacy: Path | str | None) -> bool:
    """老版本只写 config/leader_zero.json：新文件还没有时，把老姿态搬过来。"""
    target = Path(path) if path is not None else default_path()
    if target.exists() or legacy is None:
        return False
    old = Path(legacy)
    if not old.exists():
        return False
    document = load(old)
    if not document["angles"]:
        return False
    save(target, document["angles"], document["follower"],
         note="从 leader_zero.json 迁移过来的初始位置")
    return True


def summary(angles: dict[str, float] | None) -> str:
    """一行显示 Star Arm 七轴（出厂刻度）。"""
    if not angles:
        return "未设置"
    parts = []
    for joint in STAR_JOINTS:
        if joint not in angles:
            continue
        name = "夹爪" if joint == "joint7_left" else joint.replace("joint", "J")
        parts.append(f"{name}:{float(angles[joint]):+.1f}°")
    return "  ".join(parts)


def follower_text(pose: dict[str, float] | None) -> str:
    """一行显示 reBot 六轴 + 夹爪。"""
    if not pose:
        return "未设置"
    parts = [
        f"{joint.replace('joint', 'J')}:{float(pose.get(joint, 0.0)):+.1f}°"
        for joint in FOLLOWER_JOINTS
    ]
    parts.append(f"夹爪:{float(pose.get('gripper', 0.0)):.1f}mm")
    return "  ".join(parts)
