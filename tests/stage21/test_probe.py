"""阶段 21：探针本身的自测（只验测量，不碰控制）。

验四件事：
1. 统计量算得对（mean/max/p99/std/over_10ms，纯标准库）；
2. 周期采样与延迟采样的计数、水位、reset 都对；
3. PROBE 关掉时全部是空操作（不影响正常使用）；
4. 三个插桩点确实会被调用：B 走真 Mapper、C 走真 ReBotFollower._loop，
   A 只做"代码里还在"的静态守卫（它只能在真机上跑，见报告）。
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path

PI = Path(r"C:\Users\guan\Desktop\robot") / "src" / "pi_project"
sys.path.insert(0, str(PI))

os.environ["PROBE"] = "1"                      # 必须在 import probe 之前
os.environ["PROBE_OUT"] = str(Path(os.environ["TEMP"]) / "stage21_probe.txt")

import probe  # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("  OK   " if ok else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)


def reset_meters() -> None:
    for name in probe.NAMES:
        meter = probe._meters[name]
        with meter.lock:
            meter.samples.clear()
            meter.count = 0
        meter.last = None
        probe._reported[name] = 0
    probe._over_limit.clear()


# ---------------------------------------------------------------- 1. 统计量
print("=" * 72)
print("1. 统计量（纯标准库）")
print("=" * 72)

check("空样本返回 None", probe.stats([]) is None)

vals = [5.0] * 99 + [50.0]          # 99 个 5ms + 1 个 50ms
st = probe.stats(vals)
check("count 对", st["count"] == 100, str(st["count"]))
check("mean 对", abs(st["mean"] - 5.45) < 1e-9, f"{st['mean']:.4f}")
check("max 对", abs(st["max"] - 50.0) < 1e-9, f"{st['max']:.2f}")
check("p99 是 5ms（第 99 百分位还没到那根毛刺）", abs(st["p99"] - 5.0) < 1e-9, f"{st['p99']:.2f}")
check("over_10ms = 1", st["over"] == 1, str(st["over"]))
check("std 有值且 >0", st["std"] > 4.0, f"{st['std']:.3f}")

st2 = probe.stats([4.0, 6.0])
check("两点的 std = 1", abs(st2["std"] - 1.0) < 1e-9, f"{st2['std']:.4f}")
check("两点的 p99 = max", abs(st2["p99"] - 6.0) < 1e-9)
check("format 是 7 个字段", len(probe._fmt("X", st).split(",")) == 7, probe._fmt("X", st))

# ---------------------------------------------------------------- 2. 采样语义
print()
print("=" * 72)
print("2. 周期 / 延迟采样")
print("=" * 72)

reset_meters()
probe.tick("A_poll_real")                      # 第一次只记时间，不出样本
check("首帧不出样本", probe._meters["A_poll_real"].count == 0)
time.sleep(0.02)
probe.tick("A_poll_real")
check("第二帧出 1 个样本", probe._meters["A_poll_real"].count == 1)
got = probe._meters["A_poll_real"].samples[0]
check("样本在 20ms 附近", 15.0 < got < 60.0, f"{got:.1f}ms")

probe.add("D_leader_to_send", 12.5)
probe.add("D_leader_to_send", -3.0)            # 负数丢弃
probe.add("D_leader_to_send", float("nan"))    # NaN 丢弃
check("延迟采样只收合法值", probe._meters["D_leader_to_send"].count == 1,
      str(probe._meters["D_leader_to_send"].count))

probe.mark_leader()
time.sleep(0.01)
probe.observe_latency(True)
check("D 记了一次端到端", probe._meters["D_leader_to_send"].count == 2)
last = probe._meters["D_leader_to_send"].samples[-1]
check("端到端 ≥ 10ms", last >= 10.0, f"{last:.1f}ms")
probe.observe_latency(True)
check("同一个主臂样本不会被重复计", probe._meters["D_leader_to_send"].count == 2)

probe.mark_leader()
probe.observe_latency(False)
check("目标没更新时不记延迟", probe._meters["D_leader_to_send"].count == 2)

snap = probe.snapshot(reset=True)
check("snapshot 拿得到 A", "A_poll_real" in snap, str(list(snap)))
check("再取一次（带 reset）就空了（水位已推进）",
      probe.snapshot(reset=True).get("A_poll_real") is None,
      str(probe.snapshot(reset=True)))
check("不带 reset 时仍是累计值", probe.snapshot().get("A_poll_real") is not None)

# ---------------------------------------------------------------- 3. 关掉时是空操作
print()
print("=" * 72)
print("3. PROBE 关掉 = 空操作")
print("=" * 72)

reset_meters()
probe.ON = False
try:
    probe.tick("A_poll_real")
    probe.tick("A_poll_real")
    probe.add("D_leader_to_send", 9.0)
    probe.mark_leader()
    probe.observe_latency(True)
finally:
    probe.ON = True
check("关掉后不采任何样本",
      all(probe._meters[n].count == 0 for n in probe.NAMES))

# ---------------------------------------------------------------- 4. 插桩点真的被调到
print()
print("=" * 72)
print("4. 三个插桩点")
print("=" * 72)

reset_meters()

from app.mapper import Mapper  # noqa: E402

mapper = Mapper()
mapper.engage({j: 0.0 for j in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")},
              {j: 0.0 for j in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")})
for _ in range(5):
    mapper.step({"joint1": 1.0, "joint2": 0.0, "joint3": 0.0,
                 "joint4": 0.0, "joint5": 0.0, "joint6": 0.0}, 0.016)
check("B：Mapper.step 被计数", probe._meters["B_mapper_step"].count == 4,
      str(probe._meters["B_mapper_step"].count))

from app.follower import ReBotFollower  # noqa: E402


class _Motor:
    def send_mit(self, *a) -> None:
        pass


bot = ReBotFollower()
bot._motors = [_Motor() for _ in range(6)]
bot._ctrl = None
bot._enabled = True
bot._connected = True
bot._trace_done = True                      # 别让录制器掺和
thread = threading.Thread(target=bot._loop, daemon=True)
thread.start()
time.sleep(0.25)
bot._stop.set()
thread.join(timeout=2.0)
check("C：_loop 的发送帧被计数", probe._meters["C_send_frame"].count > 10,
      str(probe._meters["C_send_frame"].count))
c = probe.snapshot().get("C_send_frame")
check("C：均值在 5ms 量级", c is not None and 1.0 < c["mean"] < 40.0,
      f"{c['mean']:.2f}ms" if c else "无")

src = (PI / "starapp" / "main_window.py").read_text(encoding="utf-8")
check("A：_poll_real 里还挂着探针", 'probe.tick("A_poll_real")' in src)
check("A：还记了主臂落地时刻", "probe.mark_leader()" in src)

# ---------------------------------------------------------------- 5. 落盘
print()
print("=" * 72)
print("5. 汇总文件")
print("=" * 72)

probe.finish()
out = Path(os.environ["PROBE_OUT"])
text = out.read_text(encoding="utf-8") if out.exists() else ""
check("汇总文件已生成", out.exists(), str(out))
check("有表头", "name,count,mean_ms,max_ms,p99_ms,std_ms,over_10ms_count" in text)
check("有 FINAL 标记", "# FINAL" in text)
check("C 那行在", "C_send_frame," in text)

# ---------------------------------------------------------------- 6. 汇总开销
print()
print("=" * 72)
print("6. 汇总必须是 O(1)：以前每秒重排全部样本，跑久了会拖慢被测系统")
print("=" * 72)

# 实测（docx/22）：老实现跑到 300 秒时，一次汇总要 18ms（Windows）/ 40~60ms（Jetson），
# 而且每秒一次、随样本数线性增长 —— 那等于每秒把控制线程按 50ms，
# 表现就是「跑得越久越抖」。现在改成增量统计，样本数再多也不该变慢。
big = probe._Meter("BIG")
for i in range(20000):
    big.add(5.0 + (i % 11) * 0.5)
t0 = time.perf_counter()
st_big = big.summary()
cost_ms = (time.perf_counter() - t0) * 1000.0
check("2 万样本汇总 < 5ms", cost_ms < 5.0, f"{cost_ms:.2f} ms")
check("计数对", st_big is not None and st_big["count"] == 20000,
      str(st_big["count"] if st_big else "无"))

# 和「全量重算」的结果对齐（mean/std/max 必须一致，p99 允许抽样近似）
ref = probe.stats(list(big.samples))
check("mean 与全量重算一致",
      abs(st_big["mean"] - ref["mean"]) < 1e-9,
      f"{st_big['mean']:.6f} vs {ref['mean']:.6f}")
check("std 与全量重算一致",
      abs(st_big["std"] - ref["std"]) < 1e-9,
      f"{st_big['std']:.6f} vs {ref['std']:.6f}")
check("max 与全量重算一致", abs(st_big["max"] - ref["max"]) < 1e-12,
      f"{st_big['max']:.3f}")
check("p99 与全量重算接近（抽样近似）",
      abs(st_big["p99"] - ref["p99"]) <= 0.5 * ref["p99"] + 0.01,
      f"{st_big['p99']:.3f} vs {ref['p99']:.3f}")

print()
if FAILS:
    print(f"FAILED {len(FAILS)} 项：")
    for name in FAILS:
        print(f"  - {name}")
    sys.exit(1)
print("probe OK")
