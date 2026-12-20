"""轻量探针：实测主从链路各节拍的真实周期与抖动（只测量，绝不改控制）。

PROBE=1 才启用；不启用时所有函数第一行就返回，开销约等于一个 `if`。
代码里没有任何"常开"开关，全靠环境变量：

    PROBE=1 PROBE_OUT=/tmp/probe.txt .venv/bin/python unified.py

四个秒表：

    A_poll_real       主臂串口回读的调用周期     starapp/main_window.py::_poll_real
    B_mapper_step     主从映射的调用周期         app/mapper.py::Mapper.step
    C_send_frame      从臂 CAN 下发帧的周期      app/follower.py::ReBotFollower._loop
    D_leader_to_send  主臂采样 → 该值下发到 CAN 的端到端延迟（仅"目标有更新"的帧）
    E_serial_read     一次串口回读本身要多久（A 里除了等节拍之外真正花掉的时间）
    F_new_value       主臂角度「真的变了」的间隔（区分轮询频率与有效新值率）
    H_send_work       一个发送帧里「打包 + 发 8 个 MIT 帧」本身花掉的时间
    I_feedback_poll   20Hz 那次「排空 CAN 反馈」花掉的时间

约定：
* 采样只在**本线程**里 append 一个 float，不做 IO、不 print；
* 汇总由独立的 1Hz 后台线程做（写文件 + 可选打印）；
* 统计纯标准库：Welford 算 std，排序算 p99；不引入 numpy/scipy；
* 采样有上限（PROBE_MAX），满了就停采，不会拖垮内存。
"""

from __future__ import annotations

import atexit
import math
import os
import signal
import threading
import time

ON = os.environ.get("PROBE", "").strip() == "1"
OUT_PATH = os.environ.get("PROBE_OUT", "/tmp/probe.txt").strip() or "/tmp/probe.txt"
INTERVAL_S = max(0.2, float(os.environ.get("PROBE_INTERVAL", "1") or "1"))
MAX_SAMPLES = max(1000, int(float(os.environ.get("PROBE_MAX", "600000") or "600000")))
QUIET = os.environ.get("PROBE_QUIET", "").strip() == "1"

NAMES = (
    "A_poll_real",
    "B_mapper_step",
    "C_send_frame",
    "D_leader_to_send",
    "E_serial_read",
    "F_new_value",
    "H_send_work",
    "I_feedback_poll",
)

_stop = threading.Event()
_reporter: threading.Thread | None = None
_leader_t = 0.0
_over_limit: dict[str, bool] = {}


class _Meter:
    """一个秒表：tick() 按周期采样，add() 直接塞样本（用于延迟）。

    统计量在 add() 里增量维护（Welford），汇总时不用再遍历全部样本 ——
    以前每秒把 8 个秒表的所有样本重新过一遍 + 排序，跑到 300 秒时一次汇总要
    18ms（Windows）/ 40~60ms（Jetson），而且每秒一次、随时间线性变长。
    那是**测量本身在拖慢被测对象**：CAN 线程每秒都会被按 40~60ms，
    表现出来就是「跑得越久越抖」。
    """

    __slots__ = ("name", "count", "last", "samples", "lock",
                 "_mean", "_m2", "_max", "_over")

    def __init__(self, name: str) -> None:
        self.name = name
        self.count = 0
        self.last: float | None = None
        self.samples: list[float] = []
        self.lock = threading.Lock()
        self._mean = 0.0
        self._m2 = 0.0
        self._max = 0.0
        self._over = 0

    def add(self, dt_ms: float) -> None:
        if not (dt_ms >= 0.0) or math.isinf(dt_ms) or math.isnan(dt_ms):
            return
        with self.lock:
            self.count += 1
            delta = dt_ms - self._mean
            self._mean += delta / self.count
            self._m2 += delta * (dt_ms - self._mean)
            if dt_ms > self._max:
                self._max = dt_ms
            if dt_ms > 10.0:
                self._over += 1
            if len(self.samples) < MAX_SAMPLES:
                self.samples.append(dt_ms)
            else:
                _over_limit[self.name] = True

    def tick(self, now: float) -> None:
        last = self.last
        self.last = now
        if last is None:
            return
        self.add((now - last) * 1000.0)

    def summary(self) -> dict[str, float] | None:
        """累计统计（O(1) 取值，p99 用至多 4096 个抽样点近似）。"""
        with self.lock:
            n = self.count
            mean = self._mean
            m2 = self._m2
            vmax = self._max
            over = self._over
            if n == 0:
                return None
            stride = max(1, len(self.samples) // 4096)
            approx = self.samples[::stride] if stride > 1 else list(self.samples)
        ordered = sorted(approx)
        idx = min(len(ordered) - 1, max(0, int(math.ceil(0.99 * len(ordered))) - 1))
        return {
            "count": n,
            "mean": mean,
            "max": vmax,
            "p99": ordered[idx],
            "std": math.sqrt(m2 / n),
            "over": over,
        }


_meters: dict[str, _Meter] = {name: _Meter(name) for name in NAMES}
_reported: dict[str, int] = {name: 0 for name in NAMES}


# ---------------------------------------------------------------- 探针接口
def tick(name: str) -> None:
    """记一次周期采样（由该节拍自己的线程调用）。"""
    if not ON:
        return
    meter = _meters.get(name)
    if meter is not None:
        meter.tick(time.perf_counter())


def add(name: str, value_ms: float) -> None:
    if not ON:
        return
    meter = _meters.get(name)
    if meter is not None:
        meter.add(float(value_ms))


def mark_leader() -> None:
    """主臂这一帧数据"落地"的时刻，给端到端延迟当起点。"""
    global _leader_t
    if not ON:
        return
    _leader_t = time.perf_counter()


def observe_latency(is_new: bool) -> None:
    """目标有更新的那一帧，记一次「主臂采样 → 下发」的年龄。"""
    global _leader_t
    if not ON or not is_new:
        return
    t = _leader_t
    if t <= 0.0:
        return
    add("D_leader_to_send", (time.perf_counter() - t) * 1000.0)
    # 记完就作废，避免同一个主臂样本被重复计数
    _leader_t = 0.0


# ---------------------------------------------------------------- 统计
def stats(values: list[float]) -> dict[str, float] | None:
    """count / mean / max / p99 / std / over_10ms（纯标准库）。"""
    n = len(values)
    if n == 0:
        return None
    mean = 0.0
    m2 = 0.0
    vmax = values[0]
    over = 0
    for i, value in enumerate(values, start=1):
        delta = value - mean
        mean += delta / i
        m2 += delta * (value - mean)
        if value > vmax:
            vmax = value
        if value > 10.0:
            over += 1
    ordered = sorted(values)
    idx = min(n - 1, max(0, int(math.ceil(0.99 * n)) - 1))
    return {
        "count": n,
        "mean": mean,
        "max": vmax,
        "p99": ordered[idx],
        "std": math.sqrt(m2 / n),
        "over": over,
    }


def _fmt(name: str, st: dict[str, float]) -> str:
    return (
        f"{name},{int(st['count'])},{st['mean']:.3f},{st['max']:.3f},"
        f"{st['p99']:.3f},{st['std']:.3f},{int(st['over'])}"
    )


def snapshot(reset: bool = False) -> dict[str, dict[str, float]]:
    """取一份统计（reset=True 时把"已汇报过"的水位推到当前，用于分段）。"""
    out: dict[str, dict[str, float]] = {}
    for name in NAMES:
        meter = _meters[name]
        with meter.lock:
            start = _reported[name] if reset else 0
            values = list(meter.samples[start:])
            if reset:
                _reported[name] = len(meter.samples)
        st = stats(values)
        if st is not None:
            out[name] = st
    return out


def _write_summary(elapsed: float, final: bool = False) -> None:
    lines = [
        ("# FINAL " if final else "# running ") + f"elapsed={elapsed:.1f}s",
        "name,count,mean_ms,max_ms,p99_ms,std_ms,over_10ms_count",
    ]
    for name in NAMES:
        st = _meters[name].summary()
        if st is not None:
            lines.append(_fmt(name, st))
    over = [n for n, flag in _over_limit.items() if flag]
    if over:
        lines.append(f"# 采样上限已到（{MAX_SAMPLES}），停止采样：{','.join(over)}")
    try:
        with open(OUT_PATH, "w", encoding="utf-8") as fp:
            fp.write("\n".join(lines) + "\n")
    except OSError:
        pass


# ---------------------------------------------------------------- 汇报线程
def _report_loop() -> None:
    t0 = time.perf_counter()
    while not _stop.wait(INTERVAL_S):
        now = time.perf_counter()
        for name in NAMES:
            meter = _meters[name]
            with meter.lock:
                fresh = meter.samples[_reported[name]:]
                _reported[name] = len(meter.samples)
            st = stats(fresh)
            if st is None:
                continue
            if not QUIET:
                print(f"PROBE ivl t={now - t0:.1f}s {_fmt(name, st)}", flush=True)
        _write_summary(now - t0)


def start() -> None:
    global _reporter
    if not ON or _reporter is not None:
        return
    _reporter = threading.Thread(target=_report_loop, name="probe-report", daemon=True)
    _reporter.start()
    atexit.register(finish)


def finish() -> None:
    """收尾：停线程、写最终表、打印到 stdout。可以重复调用。"""
    if not ON:
        return
    _stop.set()
    elapsed = 0.0
    try:
        elapsed = time.perf_counter() - _t_start
    except NameError:
        pass
    _write_summary(elapsed, final=True)
    lines = [f"PROBE FINAL elapsed={elapsed:.1f}s",
             "name,count,mean_ms,max_ms,p99_ms,std_ms,over_10ms_count"]
    for name in NAMES:
        st = _meters[name].summary()
        if st is not None:
            lines.append(_fmt(name, st))
    text = "\n".join(lines)
    print(text, flush=True)
    try:
        with open(OUT_PATH, "a", encoding="utf-8") as fp:
            fp.write(text + "\n")
    except OSError:
        pass


_t_start = time.perf_counter()


def _on_signal(signum, _frame):  # pragma: no cover - 只在真进程里跑
    finish()
    os._exit(0)


if ON:                                    # 只有开了探针才挂钩子
    start()
    try:
        signal.signal(signal.SIGTERM, _on_signal)
        signal.signal(signal.SIGINT, _on_signal)
    except (ValueError, OSError):
        pass
