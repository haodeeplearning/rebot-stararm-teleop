"""主臂读数质量探测：走应用同一条读法，统计丢帧、抖动、夹爪分辨率。"""

from __future__ import annotations

import os
import statistics
import sys
import time
from pathlib import Path

_here = Path(__file__).resolve()
ROOT = Path(os.environ.get("REBOT_ROOT") or (_here.parents[2] if len(_here.parents) > 2 else Path.cwd()))
sys.path.insert(0, os.getcwd())
sys.path.insert(0, str(ROOT))

from app.leader import JOINTS, LeaderReader, StarArmLeader  # noqa: E402


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
    leader = StarArmLeader(port)
    reader = LeaderReader(leader, hz=100.0)
    time.sleep(0.5)

    samples: dict[str, list[float]] = {joint: [] for joint in JOINTS}
    stamps: list[float] = []
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        stamps.append(time.perf_counter())
        for joint in JOINTS:
            samples[joint].append(reader.angles[joint])
        time.sleep(0.01)

    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    print(f"采样 {len(stamps)} 次，跨度 {seconds:.1f}s，间隔 中位 {statistics.median(gaps) * 1000:.1f} ms")
    print()
    print("关节        范围(°)        相邻差std    最大跳变(°)  不同取值数")
    for joint in JOINTS:
        values = samples[joint]
        diffs = [b - a for a, b in zip(values, values[1:])]
        print(
            f"{joint:12s} {min(values):7.2f}..{max(values):7.2f}  "
            f"{statistics.pstdev(diffs):9.4f}  {max(abs(d) for d in diffs):10.3f}  "
            f"{len(set(round(v, 2) for v in values)):6d}"
        )
    reader.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
