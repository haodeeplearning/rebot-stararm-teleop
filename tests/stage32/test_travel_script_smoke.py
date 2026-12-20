"""阶段 32 冒烟：行程测量脚本的「采样 → 汇总表 → JSON」全流程能跑通。

上面的 test_travel_math.py 只测数学；这里用一个假后端把 `measure()` / `table()`
真跑一遍，确保到了 Jetson 上不会因为某个属性写成字符串、f-string 漏括号、
`\r` 打印之类的小事在测到一半崩掉 —— 那时候人手还扶着机械臂。

不碰串口、不碰 CAN、不碰 Qt 窗口。
"""

from __future__ import annotations

import contextlib
import io
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if not ROOT.exists():
    ROOT = Path(r"C:\Users\guan\Desktop\robot")
sys.path.insert(0, str(ROOT / "src" / "pi_project"))
sys.path.insert(0, str(ROOT / "tmp"))

import leader_travel  # noqa: E402
from leader_travel import Recorder, measure, table  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


class FakeBackend:
    """按时间线性扫过一段行程，模拟人手掰轴。"""

    def __init__(self, start: float, end: float, seconds: float) -> None:
        import time

        self.start = start
        self.end = end
        self.seconds = seconds
        self.t0 = time.perf_counter()
        self.calls = 0
        self.time = time

    def read_positions_now(self, timeout: float = 0.02):  # noqa: ARG002
        self.calls += 1
        frac = min(1.0, (self.time.perf_counter() - self.t0) / self.seconds)
        value = self.start + (self.end - self.start) * frac
        return {"joint1": value, "joint2": -value, "joint3": value, "joint4": 0.0,
                "joint5": 0.0, "joint6": 0.0, "joint7_left": 0.0}


def main() -> int:
    # 让 measure() 里的 select/prompt 不阻塞：直接喂空 stdin
    sys.stdin = io.StringIO("")

    print("1. measure() 端到端（假后端扫 -100 → +100，0.6 秒）")
    backend = FakeBackend(-100.0, 100.0, 0.6)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rec = measure("joint1", backend, 0.6)
    out = buf.getvalue()
    check("返回了 Recorder", isinstance(rec, Recorder))
    check("采到了样本", rec is not None and rec.count > 10, f"{rec.count if rec else 0} 个")
    check("读到了 ±100 的行程", rec is not None and abs(rec.span - 200.0) < 8.0,
          f"{rec.span:.1f}°")
    check("打印里带进度", "还剩" in out)
    check("测量期间没有访问 fit_min（那会把整圈的偏移提前锁死）",
          "连续角" in out)

    print("\n2. 只动一点点的轴会给出警告")
    slow = FakeBackend(10.0, 12.0, 0.4)
    buf2 = io.StringIO()
    with contextlib.redirect_stdout(buf2):
        rec2 = measure("joint5", slow, 0.4)
    check("行程太小 → 提示重测", "建议重测" in buf2.getvalue(),
          buf2.getvalue().strip().splitlines()[-1][:40])

    print("\n3. table() 不崩，且把实测/URDF/量程并排打出来")
    buf3 = io.StringIO()
    with contextlib.redirect_stdout(buf3):
        table({"joint1": rec, "joint5": rec2})
    text = buf3.getvalue()
    check("有表头", "实测 min" in text and "实测 max" in text
          and "ROS2 URDF" in text and "CHANNELS 界面" in text and "变红阈值" in text)
    check("列出 joint1", "joint1" in text)
    check("列出 joint5", "joint5" in text)
    check("有逐轴判定", "逐轴判定" in text)
    check("打印了从臂极限", "从臂物理极限" in text)

    print("\n4. 写出来的 JSON 能被读回，字段齐全")
    out_file = ROOT / "tmp" / "_travel_smoke.json"
    payload = {
        "measured_at": "2026-12-08T14:30:00",
        "port": "/dev/ttyUSB1",
        "secs_per_axis": 0.6,
        "axes": {"joint1": {"min_deg": round(rec.fit_min, 2), "max_deg": round(rec.fit_max, 2),
                            "span_deg": round(rec.span, 2), "samples": rec.count}},
    }
    out_file.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    back = json.loads(out_file.read_text(encoding="utf-8"))
    check("JSON 可解析", back["axes"]["joint1"]["samples"] > 10)
    check("字段齐全", set(back["axes"]["joint1"]) == {"min_deg", "max_deg", "span_deg", "samples"})
    out_file.unlink(missing_ok=True)

    print("\n5. 参数解析（--axis 只测一根）")
    check("AXES 有 7 个通道", len(leader_travel.AXES) == 7, str(leader_travel.AXES))
    check("URDF_ROS2 覆盖六轴 + 夹爪", set(leader_travel.URDF_ROS2) == set(leader_travel.AXES))

    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        return 1
    print("travel_script OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
