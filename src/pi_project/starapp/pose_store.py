"""自定义初始位置的持久化。

只存**舵机原始角度**（出厂刻度，单圈 ±180°），不做任何零点/偏移处理：
「设置初始位置」记下这组数，「恢复初始位置」原样下发，舵机自己的刻度一点不动。

文件格式（config/initial_pose.json）：

    {
      "time": "2026-12-03 19:20:00",
      "scale": "servo_raw_deg",
      "note": "...",
      "angles": {"joint1": 30.0, "joint2": 12.0, ...}
    }
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

JOINTS = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
    "joint7_left",
)

SCALE = "servo_raw_deg"
DEFAULT_NOTE = (
    "自定义初始位置：舵机出厂刻度（±180°，单圈），"
    "恢复时原样下发，不修改舵机零点，也不做软件偏移"
)


def _clean(value: float) -> float:
    """按舵机 0.1° 的读数精度保存，顺便把 -0.0 归一成 0.0。"""
    rounded = round(float(value), 1)
    return 0.0 if rounded == 0.0 else rounded


def save(path: Path, angles: dict[str, float], note: str = "") -> dict:
    """把一组舵机原始角度写盘，返回实际写入的 payload。"""
    payload = {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "scale": SCALE,
        "note": note or DEFAULT_NOTE,
        "angles": {joint: _clean(angles[joint]) for joint in JOINTS},
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return payload


def load(path: Path) -> tuple[dict[str, float], str] | None:
    """读回 (角度, 记录时间)；文件不存在、缺轴、数值非法时返回 None。"""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        raw = data["angles"]
        values = {joint: _clean(raw[joint]) for joint in JOINTS}
    except (OSError, ValueError, KeyError, TypeError):
        return None

    for value in values.values():
        if not math.isfinite(value) or abs(value) > 720.0:
            return None
    return values, str(data.get("time", ""))
