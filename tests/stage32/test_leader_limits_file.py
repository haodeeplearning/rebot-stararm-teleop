"""阶段 32 回归：界面量程能从实测量程文件加载，且坏文件绝不污染界面。

背景（docx/25）：这台 FL 实机的真实行程是实测出来的，写死在代码里的那张表
比实际窄（J3 只有 180°，实物 265°）。写窄的后果有两个：
  ① 3D 把超出量程的读数钳掉 —— 实物还在动，3D 一动不动；
  ② 「超出限位保护」把正常操作判成越界，锁死该轴并保持力矩。

所以量程改成「文件优先、默认兜底」。这个文件是安全相关数据，必须保证：
读不到 / 读坏了 / 写反了 / 写窄了 → 全部退回默认值，绝不把界面搞成空的。

纯离线：全部用临时文件。
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

PI = Path(__file__).resolve().parents[2] / "src" / "pi_project"
if not PI.exists():
    PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

from starapp.backend import CHANNELS, CHANNELS_DEFAULT, load_channels  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def write_tmp(payload) -> Path:
    fd = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8")
    if isinstance(payload, str):
        fd.write(payload)
    else:
        json.dump(payload, fd)
    fd.close()
    return Path(fd.name)


def ranges(channels=None) -> dict[str, tuple[float, float]]:
    return {c.joint: (c.min_deg, c.max_deg) for c in (channels or CHANNELS)}


def main() -> int:
    print("1. 文件不存在 → 全部用内置默认值")
    missing = Path(tempfile.gettempdir()) / "_no_such_limits_file.json"
    loaded = load_channels(missing)
    check("返回 7 个通道", len(loaded) == 7, str(len(loaded)))
    check("与默认值完全一致", ranges(loaded) == ranges(CHANNELS_DEFAULT))

    print("\n2. 正常文件 → 覆盖对应轴")
    good = write_tmp({"joints": {
        "joint1": {"min_deg": -106.2, "max_deg": 86.0},
        "joint3": {"min_deg": -267.7, "max_deg": -2.5},
    }})
    loaded = load_channels(good)
    got = ranges(loaded)
    check("J1 用实测 -106.2/+86.0", got["joint1"] == (-106.2, 86.0), str(got["joint1"]))
    check("J3 用实测 -267.7/-2.5", got["joint3"] == (-267.7, -2.5), str(got["joint3"]))
    check("没写的轴保持默认", got["joint5"] == ranges(CHANNELS_DEFAULT)["joint5"], str(got["joint5"]))
    check("servo_id 不被动", [c.servo_id for c in loaded] == [0, 1, 2, 3, 4, 5, 6])
    check("speed_dps 不被动",
          [c.speed_dps for c in loaded] == [c.speed_dps for c in CHANNELS_DEFAULT])
    good.unlink(missing_ok=True)

    print("\n3. 坏文件 → 退回默认，不抛异常")
    for label, payload in (
        ("不是 JSON", "{ this is not json"),
        ("是列表不是字典", [1, 2, 3]),
        ("没有 joints 段", {"foo": 1}),
        ("joints 是列表", {"joints": [1, 2]}),
    ):
        path = write_tmp(payload)
        try:
            loaded = load_channels(path)
            ok = ranges(loaded) == ranges(CHANNELS_DEFAULT)
        except Exception as exc:  # noqa: BLE001
            ok = False
            label += f"（抛异常 {exc}）"
        check(f"{label} → 用默认值", ok)
        path.unlink(missing_ok=True)

    print("\n4. 单轴数据不合法 → 只有那一轴退回默认")
    cases = {
        "min >= max": {"min_deg": 10.0, "max_deg": -10.0},
        "差值为 0": {"min_deg": 5.0, "max_deg": 5.0},
        "只有 min": {"min_deg": -5.0},
        "不是数字": {"min_deg": "abc", "max_deg": 10.0},
        "超出 ±400": {"min_deg": -500.0, "max_deg": 10.0},
        "行程 < 2°（手滑）": {"min_deg": 0.0, "max_deg": 1.0},
    }
    default_j2 = ranges(CHANNELS_DEFAULT)["joint2"]
    for label, item in cases.items():
        path = write_tmp({"joints": {"joint2": item, "joint6": {"min_deg": -166.8, "max_deg": 138.1}}})
        got = ranges(load_channels(path))
        check(f"{label} → J2 用默认 {default_j2}", got["joint2"] == default_j2, str(got["joint2"]))
        check(f"{label} → 同文件里的 J6 仍然生效", got["joint6"] == (-166.8, 138.1), str(got["joint6"]))
        path.unlink(missing_ok=True)

    print("\n5. BOM 文件也能读（Windows 记事本存的 JSON 带 BOM）")
    path = Path(tempfile.gettempdir()) / "_bom_limits.json"
    path.write_text('\ufeff{"joints": {"joint4": {"min_deg": -105.1, "max_deg": 93.3}}}', encoding="utf-8")
    got = ranges(load_channels(path))
    check("J4 读到 -105.1/93.3", got["joint4"] == (-105.1, 93.3), str(got["joint4"]))
    path.unlink(missing_ok=True)

    print("\n6. 当前进程实际生效的量程（部署后就是文件里的值）")
    for joint, (low, high) in ranges().items():
        dlow, dhigh = ranges(CHANNELS_DEFAULT)[joint]
        flag = "" if (low, high) == (dlow, dhigh) else "  ← 文件覆盖"
        print(f"    {joint:<12} {low:+8.2f} ~ {high:+8.2f}{flag}")
    check("每个通道 low < high", all(c.min_deg < c.max_deg for c in CHANNELS))

    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        return 1
    print("leader_limits_file OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
