"""把探针（PROBE=1）打的日志汇总成一张表。

输入是 run 时被重定向的日志（里面每行是每秒一条 `PROBE ivl t=..s name,count,mean,max,p99,std,over`），
输出三段（静止 / 慢掰 / 快掰）+ 全程的 A/B/C/D 统计，以及毛刺 Top N。

用法：
    env\\python310\\python.exe src\\pi_project\\tools\\diag\\probe_report.py tmp\\unified_probe.log
    ... probe_report.py 日志 [t0] [段长1] [段长2] [段长3]

说明（诚实标注）：
* count / mean / max / over 是精确加总；
* std 用「总方差分解」合并，也是精确的；
* p99 只能取各秒 p99 的最大值 —— 每秒只汇报了一个分位点，这是**保守上界**，
  真实 p99 不会比它大。
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path

LINE = re.compile(r"^PROBE ivl t=([0-9.]+)s (?P<name>[A-Za-z_]+),")
STAT = re.compile(
    r"^(?P<name>[A-Za-z_]+),(?P<n>\d+),(?P<mean>[-\d.]+),(?P<max>[-\d.]+),"
    r"(?P<p99>[-\d.]+),(?P<std>[-\d.]+),(?P<over>\d+)$"
)
TITLES = {
    "A_poll_real": "A 主臂串口回读",
    "B_mapper_step": "B 主从映射",
    "C_send_frame": "C CAN 下发帧",
    "D_leader_to_send": "D 主臂→下发延迟",
    "E_serial_read": "E 串口读本身",
    "F_new_value": "F 有效新值间隔",
    "H_send_work": "H 发送本身耗时",
    "I_feedback_poll": "I 反馈排空耗时",
}
ORDER = (
    "A_poll_real",
    "B_mapper_step",
    "C_send_frame",
    "D_leader_to_send",
    "E_serial_read",
    "F_new_value",
    "H_send_work",
    "I_feedback_poll",
)
HZ_NAMES = {"A_poll_real", "B_mapper_step", "C_send_frame", "F_new_value"}


def parse(path: Path):
    series: dict[str, list[tuple[float, int, float, float, float, float, int]]] = {
        name: [] for name in ORDER
    }
    timeline: list[tuple[float, str]] = []
    t_now = 0.0
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE.match(raw.strip())
        if not m:
            if raw.strip() and not raw.startswith("PROBE FINAL"):
                timeline.append((t_now, raw.strip()))
            continue
        t_now = float(m.group(1))
        body = raw.strip().split("s ", 1)[1]
        st = STAT.match(body)
        if st and st.group("name") in series:
            series[st.group("name")].append(
                (
                    t_now,
                    int(st.group("n")),
                    float(st.group("mean")),
                    float(st.group("max")),
                    float(st.group("p99")),
                    float(st.group("std")),
                    int(st.group("over")),
                )
            )
    return series, timeline


def agg(rows) -> dict[str, float] | None:
    rows = [r for r in rows if r[1] > 0]
    if not rows:
        return None
    n = sum(r[1] for r in rows)
    mean = sum(r[1] * r[2] for r in rows) / n
    var = sum(r[1] * (r[5] ** 2 + (r[2] - mean) ** 2) for r in rows) / n
    return {
        "count": n,
        "mean": mean,
        "max": max(r[3] for r in rows),
        "p99": max(r[4] for r in rows),
        "std": math.sqrt(var),
        "over": sum(r[6] for r in rows),
    }


def show(title: str, table: dict[str, dict[str, float]], note: str = "") -> None:
    print()
    print(title + (f"   {note}" if note else ""))
    print(f"  {'节拍':<16}{'count':>8}{'平均频率':>10}{'mean_ms':>9}{'max_ms':>9}"
          f"{'p99_ms':>9}{'std_ms':>8}{'over_10ms':>10}{'超标%':>7}")
    for name in ORDER:
        st = table.get(name)
        if not st:
            continue
        hz = 1000.0 / st["mean"] if st["mean"] > 0 else 0.0
        pct = 100.0 * st["over"] / st["count"] if st["count"] else 0.0
        hz_text = f"{hz:>9.1f}Hz" if name in HZ_NAMES else f"{'—':>10}"
        print(f"  {TITLES.get(name, name):<16}{int(st['count']):>8}{hz_text}"
              f"{st['mean']:>9.2f}{st['max']:>9.2f}{st['p99']:>9.2f}"
              f"{st['std']:>8.2f}{int(st['over']):>10}{pct:>6.0f}%")


def draw(png: Path, series, t0: float, bounds: list[float], names: list[str]) -> None:
    """画两张：每秒频率、每秒最大间隔。"""
    from PySide6.QtCore import QPointF, QRectF, Qt
    from PySide6.QtGui import QColor, QFont, QFontDatabase, QImage, QPainter, QPen
    from PySide6.QtWidgets import QApplication

    _app = QApplication.instance() or QApplication([])
    family = ""
    for cand in (r"C:\Windows\Fonts\msyh.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        if Path(cand).exists() and QFontDatabase.addApplicationFont(cand) >= 0:
            for fam in QFontDatabase.families():
                if any(k in fam for k in ("YaHei", "Noto Sans CJK", "SimHei")):
                    family = fam
                    break
        if family:
            break

    def font(size: int, bold: bool = False) -> QFont:
        f = QFont(family, size) if family else QFont(size)
        if bold:
            f.setBold(True)
        return f

    colors = {"A_poll_real": "#d32f2f", "B_mapper_step": "#1976d2",
              "C_send_frame": "#2e7d32", "D_leader_to_send": "#7b1fa2"}
    W, H = 1680, 1000
    img = QImage(W, H, QImage.Format.Format_RGB32)
    img.fill(QColor("#ffffff"))
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

    left, right, top = 110, W - 60, 110
    heights = [230, 230, 230]
    gap = 76
    panels = [
        ("A 主臂串口回读 / B 主从映射  每秒频率（Hz）", ("A_poll_real", "B_mapper_step"),
         lambda r: 1000.0 / r[2] if r[2] > 0 else 0.0),
        ("C CAN 下发帧  每秒频率（Hz）", ("C_send_frame",),
         lambda r: 1000.0 / r[2] if r[2] > 0 else 0.0),
        ("每秒最大间隔（ms）  红=A/B  绿=C", ("A_poll_real", "B_mapper_step", "C_send_frame"),
         lambda r: r[3]),
    ]
    y = top
    for (title, _names, _getter), hh in zip(panels, heights):
        box = QRectF(left, y, right - left, hh)
        p.setPen(QPen(QColor("#dddddd"), 1))
        p.drawRect(box)
        p.setPen(QColor("#222222"))
        p.setFont(font(12))
        p.drawText(QPointF(left, y - 14), title)
        y += hh + gap

    t_min, t_max = bounds[0], bounds[-1]
    for i, hh in enumerate(heights):
        box = QRectF(left, top + i * (heights[0] + gap), right - left, hh)
        for lo, hi, label in zip(bounds[:-1], bounds[1:], names):
            x = box.left() + (lo - t_min) / max(t_max - t_min, 1e-9) * box.width()
            p.setPen(QPen(QColor("#eeeeee"), 1, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(x, box.top()), QPointF(x, box.bottom()))
            p.setPen(QColor("#999999"))
            p.setFont(font(10))
            p.drawText(QPointF(x + 6, box.top() + 30), label)

    CAP_MS = 200.0            # 第 3 张图只画 ≤200ms 的点，超出的异常单独在表里说
    for i, (title, panel_series, getter) in enumerate(panels):
        box = QRectF(left, top + i * (heights[0] + gap), right - left, heights[0])
        rows = [r for n in panel_series for r in series[n]
                if r[1] > 0 and t_min <= r[0] <= t_max and getter(r) <= CAP_MS]
        hi = max((getter(r) for r in rows), default=1.0)
        lo = 0.0
        p.setPen(QColor("#666666"))
        p.setFont(font(10))
        p.drawText(QPointF(box.left() + 6, box.top() + 15), f"{hi:.0f}")
        p.drawText(QPointF(box.left() + 6, box.bottom() - 5), f"{lo:.0f}")
        for name in panel_series:
            pts: list[QPointF] = []
            last_t = None
            for r in series[name]:
                if r[1] <= 0 or not (t_min <= r[0] <= t_max):
                    continue
                value = getter(r)
                if value > CAP_MS:            # 断开：这条线本来就没在跑，别连过去
                    last_t = None
                    if pts:
                        p.setPen(QPen(QColor(colors[name]), 1.8))
                        p.drawPolyline(pts)
                        pts = []
                    continue
                if last_t is not None and r[0] - last_t > 2.5:
                    if pts:
                        p.setPen(QPen(QColor(colors[name]), 1.8))
                        p.drawPolyline(pts)
                    pts = []
                last_t = r[0]
                px = box.left() + (r[0] - t_min) / max(t_max - t_min, 1e-9) * box.width()
                py = box.bottom() - (value - lo) / max(hi - lo, 1e-9) * box.height()
                pts.append(QPointF(px, py))
            if pts:
                p.setPen(QPen(QColor(colors[name]), 1.8))
                p.drawPolyline(pts)

    in_win = lambda name: [r for r in series[name] if r[1] > 0 and t_min <= r[0] <= t_max]  # noqa: E731
    a_st = agg(in_win("A_poll_real"))
    b_st = agg(in_win("B_mapper_step"))
    c_st = agg(in_win("C_send_frame"))
    p.setPen(QColor("#111111"))
    p.setFont(font(16, bold=True))
    p.drawText(
        QPointF(left, 52),
        f"探针实测（使能后 {t_max - t_min:.0f}s）："
        f"A 主臂回读 ≈ {1000.0 / a_st['mean']:.1f} Hz   "
        f"B 映射 ≈ {1000.0 / b_st['mean']:.1f} Hz   "
        f"C 下发 ≈ {1000.0 / c_st['mean']:.1f} Hz",
    )
    p.setFont(font(11))
    p.setPen(QColor("#555555"))
    p.drawText(QPointF(left, 78), "红=A 主臂串口回读   绿=C CAN 下发帧   虚线=三段分界（静止 / 慢掰 / 快掰）")
    p.end()
    img.save(str(png))


def main() -> int:
    if len(sys.argv) < 2:
        return 1
    path = Path(sys.argv[1])
    series, timeline = parse(path)
    c_rows = series["C_send_frame"]
    if not c_rows:
        print("日志里没有 C 的样本：确认当时从臂是否上过使能")
        return 1

    t_start = sys.argv[2] if len(sys.argv) > 2 else None
    if t_start is not None:
        t0 = float(t_start)
    else:
        t0 = next(r[0] for r in c_rows if r[1] > 0)
    t_end = max(r[0] for r in c_rows if r[1] > 0)
    seg = [float(x) for x in sys.argv[3:6]] or [40.0, 40.0, 40.0]

    print("=" * 96)
    print(f"日志 {path}")
    print(f"C 的第一帧（= 从臂上使能）在 t={t0:.1f}s；C 的最后一帧在 t={t_end:.1f}s；"
          f"使能时长 {t_end - t0:.1f}s")
    bounds = [t0]
    for s in seg:
        bounds.append(bounds[-1] + s)
    names = ["第 1 段", "第 2 段", "第 3 段"]

    for i in range(len(seg)):
        lo, hi = bounds[i], bounds[i + 1]
        table = {n: agg([r for r in series[n] if lo <= r[0] < hi]) for n in ORDER}
        show(f"{names[i]}  t={lo:.0f}~{hi:.0f}s", {k: v for k, v in table.items() if v})

    table = {n: agg([r for r in series[n] if t0 <= r[0] <= t_end]) for n in ORDER}
    show(f"使能全程  t={t0:.0f}~{t_end:.0f}s", {k: v for k, v in table.items() if v},
         "（p99 为保守上界，见文件头说明）")

    print()
    print("毛刺 Top 8（按每秒最大间隔排序，看清是哪个节拍、落在第几秒）")
    spikes = []
    for n in ORDER:
        for r in series[n]:
            if r[1] > 0 and r[0] >= t0:
                spikes.append((r[3], r[0], n))
    spikes.sort(reverse=True)
    seg_of = {}
    for i in range(len(seg)):
        seg_of[i] = (bounds[i], bounds[i + 1])
    for value, t, n in spikes[:8]:
        where = "使能前"
        for i, (lo, hi) in seg_of.items():
            if lo <= t < hi:
                where = names[i]
        print(f"  {value:9.2f} ms   {TITLES.get(n, n):<16} t={t:7.1f}s   {where}")

    print()
    print("关键事件时间线（相对探针启动）")
    for t, text in timeline:
        print(f"  t={t:7.1f}s  {text[:96]}")

    if "--png" in sys.argv:
        png = path.with_suffix(".png")
        draw(png, series, t0, bounds, names)
        print()
        print(f"图已保存：{png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
