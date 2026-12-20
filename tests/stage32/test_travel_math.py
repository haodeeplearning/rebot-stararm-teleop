"""阶段 32 回归：行程测量脚本的数学（tmp/leader_travel.py）不能撒谎。

为什么值得单独测：第 2 步的实测结果会成为后续改量程/改限位的**唯一依据**，
如果它把「走到 ±180 折返点」算成 360° 行程，或者把没掰动的轴算成有行程，
后面所有判断都是错的。

这里用合成数据（不需要串口、不需要硬件）验证：
* `fit_into()` 能把折返点两侧的读数归到同一圈；
* J2 从 0° 掰到 +179.9° 再越过折返点读成 -180°，行程算出来必须是 ~180°，不是 ~360°；
* 真正超程的读数要保留（不能被"挪"进量程里假装合格）；
* `Recorder` 的 span / 样本数 / 累计动作正确。
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if not ROOT.exists():
    ROOT = Path(r"C:\Users\guan\Desktop\robot")
sys.path.insert(0, str(ROOT / "src" / "pi_project"))
sys.path.insert(0, str(ROOT / "tmp"))

from leader_travel import Recorder, fit_into, wrap180  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def near(a: float, b: float, tol: float = 0.05) -> bool:
    return abs(a - b) <= tol


def main() -> int:
    print("1. wrap180")
    for value, want in ((0.0, 0.0), (179.9, 179.9), (180.0, -180.0), (-180.0, -180.0),
                        (360.0, 0.0), (-190.0, 170.0), (190.0, -170.0)):
        check(f"wrap180({value:+.0f}) = {want:+.0f}", near(wrap180(value), want), f"{wrap180(value):+.2f}")

    print("\n2. fit_into：折返点两侧归到同一圈")
    check("179.9 落进 J3 量程 (-180,0] → -180.1", near(fit_into(179.9, -180.0, 0.0), -180.1),
          f"{fit_into(179.9, -180.0, 0.0):+.2f}")
    check("-179.9 原样", near(fit_into(-179.9, -180.0, 0.0), -179.9))
    check("-90 原样", near(fit_into(-90.0, -180.0, 0.0), -90.0))
    check("0 原样", near(fit_into(0.0, -180.0, 0.0), 0.0))
    check("J2: -180 落进 (0,180] → +180", near(fit_into(-180.0, 0.0, 180.0), 180.0),
          f"{fit_into(-180.0, 0.0, 180.0):+.2f}")
    # 真超程必须保留，不能"挪"成合格
    check("J1 的 +140 超出 (±106) 仍报 +140", near(fit_into(140.0, -105.0, 106.0), 140.0),
          f"{fit_into(140.0, -105.0, 106.0):+.2f}")
    check("J1 的 -140 超出 (±106) 仍报 -140", near(fit_into(-140.0, -105.0, 106.0), -140.0),
          f"{fit_into(-140.0, -105.0, 106.0):+.2f}")

    print("\n3. Recorder：J2 从 0 掰到 179.9 再越过折返点读成 -180")
    rec = Recorder("joint2", 0.0, 180.0)
    for i in range(0, 1801):              # 0.0 → 180.0，步长 0.1
        value = i / 10.0
        rec.add(wrap180(value))           # 舵机读数 ±180 归一化
    check("样本数 1801", rec.count == 1801, str(rec.count))
    check("min ≈ 0", near(rec.fit_min, 0.0, 0.2), f"{rec.fit_min:+.2f}")
    check("max ≈ 180", near(rec.fit_max, 180.0, 0.2), f"{rec.fit_max:+.2f}")
    check("行程 ≈ 180°（不是 360°）", near(rec.span, 180.0, 0.4), f"{rec.span:.2f}")
    check("累计动作 ≈ 180°（折返点只算一次）", near(rec.delta_total, 180.0, 0.4),
          f"{rec.delta_total:.2f}")

    print("\n4. Recorder：整段都在折返点另一侧（J2 读数 -170 ~ -10）")
    rec2 = Recorder("joint2", 0.0, 180.0)
    for i in range(0, 1601):
        rec2.add(wrap180(-170.0 + i / 10.0))    # -170 → -10
    check("行程 ≈ 160°", near(rec2.span, 160.0, 0.4), f"{rec2.span:.2f}")

    print("\n5. Recorder：没动过（一直 37.5°）")
    rec3 = Recorder("joint5", -60.0, 60.0)
    for _ in range(500):
        rec3.add(37.5)
    check("行程 = 0", near(rec3.span, 0.0), f"{rec3.span:.2f}")
    check("累计动作 = 0", near(rec3.delta_total, 0.0), f"{rec3.delta_total:.2f}")

    print("\n6. Recorder：J3 从 0 掰到 -180（读数 ±180 归一化，会翻成 +180）")
    rec4 = Recorder("joint3", -180.0, 0.0)
    for i in range(0, 1801):
        rec4.add(wrap180(0.0 - i / 10.0))
    check("min ≈ -180", near(rec4.fit_min, -180.0, 0.2), f"{rec4.fit_min:+.2f}")
    check("max ≈ 0", near(rec4.fit_max, 0.0, 0.2), f"{rec4.fit_max:+.2f}")
    check("行程 ≈ 180°", near(rec4.span, 180.0, 0.4), f"{rec4.span:.2f}")

    print("\n7. 超程要如实报出来（J6 掰到 ±190）")
    rec5 = Recorder("joint6", -164.0, 163.0)
    for i in range(0, 3801):
        rec5.add(wrap180(-190.0 + i / 10.0))
    check("min ≈ -190（越界不被吞掉）", near(rec5.fit_min, -190.0, 0.2), f"{rec5.fit_min:+.2f}")
    check("max ≈ +190", near(rec5.fit_max, 190.0, 0.2), f"{rec5.fit_max:+.2f}")
    check("行程 ≈ 380°", near(rec5.span, 380.0, 0.4), f"{rec5.span:.2f}")

    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        return 1
    print("travel_math OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
