"""从臂力矩录制的分析报告。

读 follower.py 在 REBOT_TRACE 下落的 CSV（200Hz：指令 / 实际 / 力矩 / 反馈序号），
回答一个问题：**「力矩来回震荡」到底是哪种病**。

  用法： env\\python310\\python.exe src\\pi_project\\tools\\diag\\trace_report.py 路径.csv
         （不给路径就找 tmp\\trace\\torque.csv）

输出三样东西：
1. 控制环的节拍统计（dt 中位数/长尾/超过 10ms 的比例）→ 有没有被 GUI 抢 GIL；
2. 每个关节的力矩/实际角振荡幅度、穿越零点的频率、FFT 主频 → 自激还是混叠；
3. 一张图（力矩 / 实际角与指令 / 帧间隔），默认取幅度最大的那个关节。
"""

from __future__ import annotations

import csv
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]          # src/pi_project/tools/diag/该文件 → robot
OUT = ROOT / "tmp" / "trace"


def load(path: Path):
    with path.open(encoding="utf-8") as fp:
        reader = csv.DictReader(fp)
        rows = [r for r in reader if r.get("t")]
    if not rows:
        raise SystemExit(f"{path} 里没有数据行")
    return rows


def fnum(row: dict, key: str) -> float:
    value = row.get(key, "")
    try:
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


def segments(rows: list[dict], min_len: int = 40) -> list[tuple[int, int]]:
    """按 enabled 的 0→1 / 1→0 切段。"""
    out: list[tuple[int, int]] = []
    start = None
    for i, row in enumerate(rows):
        on = row.get("enabled") == "1"
        if on and start is None:
            start = i
        elif not on and start is not None:
            if i - start >= min_len:
                out.append((start, i))
            start = None
    if start is not None and len(rows) - start >= min_len:
        out.append((start, len(rows)))
    return out


def uniform(t: np.ndarray, v: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """线性重采样到等间隔网格（FFT 需要）。"""
    t0, t1 = float(t[0]), float(t[-1])
    n = max(8, int((t1 - t0) / dt))
    grid = t0 + np.arange(n) * dt
    return grid, np.interp(grid, t, v)


def dominant(x: np.ndarray, dt: float) -> tuple[float, float]:
    """返回 (主频 Hz, 该频点能量占比)。去均值 + 汉宁窗。"""
    x = np.asarray(x, dtype=float)
    x = x - x.mean()
    if x.size < 16 or not np.any(np.isfinite(x)):
        return float("nan"), float("nan")
    win = np.hanning(x.size)
    spec = np.abs(np.fft.rfft(x * win))
    freqs = np.fft.rfftfreq(x.size, dt)
    if spec.size < 3:
        return float("nan"), float("nan")
    spec[0] = 0.0                                    # 去掉直流
    k = int(np.argmax(spec))
    total = float(np.sum(spec ** 2)) or 1.0
    return float(freqs[k]), float(spec[k] ** 2 / total)


def zero_cross_rate(x: np.ndarray, span_s: float) -> float:
    """去均值后每秒穿越零点的次数（震荡越剧烈越高；单调变化≈0）。"""
    x = np.asarray(x, dtype=float) - np.mean(x)
    if x.size < 3 or span_s <= 0:
        return float("nan")
    s = np.sign(x)
    s = s[s != 0]
    if s.size < 2:
        return 0.0
    return float(np.count_nonzero(np.diff(s))) / span_s


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT / "torque.csv"
    if not path.exists():
        raise SystemExit(f"找不到录制文件：{path}")
    rows = load(path)
    print(f"文件 {path}：{len(rows)} 行")

    t = np.array([fnum(r, "t") for r in rows])
    span_all = float(t[-1] - t[0])
    print(f"时长 {span_all:.1f}s，名义 {len(rows) / max(span_all, 1e-9):.0f} Hz")

    # ---------------------------------------------------------------- 1. 节拍
    dt_ms = np.array([fnum(r, "dt_ms") for r in rows])
    dt_ms = dt_ms[np.isfinite(dt_ms)]
    if dt_ms.size:
        p = np.percentile(dt_ms, [50, 95, 99, 100])
        print()
        print("== 控制环节拍（dt_ms）==")
        print(f"  中位 {p[0]:.2f}   p95 {p[1]:.2f}   p99 {p[2]:.2f}   最大 {p[3]:.2f}")
        over10 = float(np.mean(dt_ms > 10.0)) * 100
        over20 = float(np.mean(dt_ms > 20.0)) * 100
        print(f"  超过 10ms 的帧 {over10:.1f}%    超过 20ms 的帧 {over20:.1f}%")
        print(f"  对应实际发送频率 ≈ {1000.0 / max(np.median(dt_ms), 1e-6):.0f} Hz")

    # ---------------------------------------------------------------- 2. 反馈新鲜度
    print()
    print("== 反馈帧频率（每个关节的 seq 增量）==")
    for j in range(6):
        seq = np.array([fnum(r, f"seq{j + 1}") for r in rows])
        seq = seq[np.isfinite(seq) & (seq >= 0)]
        if seq.size < 3:
            print(f"  J{j + 1}: 没有反馈序号")
            continue
        steps = np.diff(seq)
        steps = steps[steps >= 0]
        moved = int(np.count_nonzero(steps))
        rate = float(np.sum(steps)) / max(span_all, 1e-9)
        print(f"  J{j + 1}: {rate:5.0f} 帧/s（{moved} 次更新 / {len(seq)} 次采样）")

    # ---------------------------------------------------------------- 3. 分段振荡
    segs = segments(rows)
    if not segs:
        raise SystemExit("没有找到「使能中」的连续片段，没法分析")
    start, end = max(segs, key=lambda s: s[1] - s[0])
    print()
    print(f"== 最长使能段：第 {start}~{end} 行，{t[end - 1] - t[start]:.1f}s ==")

    med_dt = float(np.median(dt_ms)) / 1000.0 if dt_ms.size else 0.005
    grid = None
    results = []
    for j in range(6):
        tau = np.array([fnum(r, f"tq{j + 1}") for r in rows[start:end]])
        act = np.array([fnum(r, f"a{j + 1}") for r in rows[start:end]])
        des = np.array([fnum(r, f"d{j + 1}") for r in rows[start:end]])
        if not np.any(np.isfinite(tau)):
            continue
        tt = t[start:end]
        grid, tau_u = uniform(tt, np.nan_to_num(tau, nan=0.0), med_dt)
        _, act_u = uniform(tt, np.nan_to_num(act, nan=0.0), med_dt)
        _, des_u = uniform(tt, np.nan_to_num(des, nan=0.0), med_dt)
        seg_s = float(tt[-1] - tt[0])
        f_tau, share_tau = dominant(tau_u, med_dt)
        f_act, share_act = dominant(act_u, med_dt)
        results.append(
            {
                "joint": f"J{j + 1}",
                "tau_std": float(np.nanstd(tau)),
                "tau_pp": float(np.nanmax(tau) - np.nanmin(tau)),
                "tau_mean": float(np.nanmean(tau)),
                "zc": zero_cross_rate(tau_u, seg_s),
                "f_tau": f_tau,
                "share_tau": share_tau,
                "act_pp": float(np.nanmax(act) - np.nanmin(act)),
                "des_pp": float(np.nanmax(des) - np.nanmin(des)),
                "f_act": f_act,
                "share_act": share_act,
                "tau_u": tau_u,
                "act_u": act_u,
                "des_u": des_u,
            }
        )

    print()
    print("== 各关节（使能段内）==")
    print(f"  {'':3} {'力矩均值':>9} {'峰峰':>7} {'标准差':>7} {'穿零/秒':>8} "
          f"{'力矩主频':>9} {'实际角峰峰':>11} {'指令峰峰':>9}")
    for r in results:
        print(
            f"  {r['joint']:3} {r['tau_mean']:+9.3f} {r['tau_pp']:7.3f} {r['tau_std']:7.3f} "
            f"{r['zc']:8.1f} {r['f_tau']:9.2f} {r['act_pp']:11.3f} {r['des_pp']:9.3f}"
        )

    worst = max(results, key=lambda r: r["tau_std"])
    print()
    print(f"  力矩波动最大：{worst['joint']}（标准差 {worst['tau_std']:.3f} Nm，"
          f"峰峰 {worst['tau_pp']:.3f} Nm，主频 {worst['f_tau']:.2f} Hz）")
    print(f"  该关节实际角在动：{worst['act_pp']:.3f}°，指令在动：{worst['des_pp']:.3f}°")
    if worst["des_pp"] < 0.05 and worst["tau_std"] > 0.05:
        print("  → 指令几乎没动而力矩在荡：不是台阶问题，是闭环自激/机械共振")
    if worst["act_pp"] < 0.05 and worst["tau_std"] > 0.05:
        print("  → 机械几乎没动而力矩在荡：力矩读数在抖（编码器量化 × 高 Kp），或真的在极限环里")
    if worst["zc"] > 20:
        print("  → 每秒穿零 20 次以上：频率偏高，先怀疑反馈混叠/采样，再怀疑增益")

    # ---------------------------------------------------------------- 4. 画图
    OUT.mkdir(parents=True, exist_ok=True)
    png = OUT / "trace_report.png"
    span = float(grid[-1] - grid[0]) if grid is not None else 1.0
    win = min(4.0, span)
    i0 = max(0, int((span - win) / 2.0 / med_dt))
    i1 = min(len(grid), i0 + int(win / med_dt))
    sl = slice(i0, i1)

    from PySide6.QtCore import QPointF, QRectF
    from PySide6.QtGui import QColor, QFont, QFontDatabase, QImage, QPainter, QPen
    from PySide6.QtWidgets import QApplication

    app = QApplication.instance() or QApplication([])   # noqa: F841

    # 中文字体：Windows 的 Qt 有时找不到系统字体，找不到就退回英文标签
    family = ""
    for cand in (
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    ):
        if Path(cand).exists() and QFontDatabase.addApplicationFont(cand) >= 0:
            for fam in QFontDatabase.families():
                if any(k in fam for k in ("YaHei", "SimHei", "Noto Sans CJK", "Source Han")):
                    family = fam
                    break
        if family:
            break

    def L(zh: str, en: str) -> str:
        return zh if family else en

    def font(size: int, bold: bool = False) -> QFont:
        f = QFont(family, size) if family else QFont(size)
        if bold:
            f.setBold(True)
        return f

    W, H = 1600, 1020
    img = QImage(W, H, QImage.Format.Format_RGB32)
    img.fill(QColor("#ffffff"))
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing, True)

    left, right, top = 110, W - 60, 96
    panels = [
        (L("力矩 τ (Nm)", "torque (Nm)"), worst["joint"]),
        (L("实际角 / 指令角 (°)", "actual / command (deg)"), worst["joint"]),
        (L("帧间隔 dt (ms)", "frame interval dt (ms)"), ""),
    ]
    heights = [300, 300, 200]
    gap = 62
    y = top
    for (title, joint), hh in zip(panels, heights):
        box = QRectF(left, y, right - left, hh)
        p.setPen(QPen(QColor("#dddddd"), 1))
        p.drawRect(box)
        p.setPen(QColor("#222222"))
        p.setFont(font(11))
        p.drawText(QPointF(left, y - 12), title + (f"  {joint}" if joint else ""))
        y += hh + gap

    def draw_series(box: QRectF, xs: np.ndarray, ys: np.ndarray, color: str, width: float = 1.6):
        if xs.size < 2:
            return
        lo, hi = float(np.min(ys)), float(np.max(ys))
        if hi - lo < 1e-9:
            lo, hi = lo - 1.0, hi + 1.0
        pad = (hi - lo) * 0.12
        lo, hi = lo - pad, hi + pad
        x0, x1 = float(xs[0]), float(xs[-1])
        p.setPen(QPen(QColor(color), width))
        path = []
        for xv, yv in zip(xs, ys):
            px = box.left() + (xv - x0) / max(x1 - x0, 1e-9) * box.width()
            py = box.bottom() - (yv - lo) / (hi - lo) * box.height()
            path.append(QPointF(px, py))
        p.drawPolyline(path)
        p.setPen(QColor("#666666"))
        p.setFont(font(10))
        # 刻度值画在框内左上/左下，避免和上面的标题打架
        p.drawText(QPointF(box.left() + 6, box.top() + 15), f"{hi:.3f}")
        p.drawText(QPointF(box.left() + 6, box.bottom() - 5), f"{lo:.3f}")

    tt = grid[sl]
    box1 = QRectF(left, top, right - left, heights[0])
    draw_series(box1, tt, worst["tau_u"][sl], "#d32f2f", 1.4)
    box2 = QRectF(left, top + heights[0] + gap, right - left, heights[1])
    draw_series(box2, tt, worst["des_u"][sl], "#1976d2", 1.4)
    draw_series(box2, tt, worst["act_u"][sl], "#f9a825", 1.2)
    box3 = QRectF(left, top + heights[0] + heights[1] + 2 * gap, right - left, heights[2])
    dt_win = dt_ms[i0:i1] if dt_ms.size >= i1 else dt_ms
    if dt_win.size > 1:
        draw_series(box3, np.arange(dt_win.size) * med_dt, np.asarray(dt_win, float), "#388e3c", 1.2)

    p.setPen(QColor("#111111"))
    p.setFont(font(15, bold=True))
    p.drawText(
        QPointF(left, 46),
        L(
            f"从臂力矩诊断：{worst['joint']} 主频 {worst['f_tau']:.2f} Hz，"
            f"峰峰 {worst['tau_pp']:.2f} Nm，实际角峰峰 {worst['act_pp']:.2f}°",
            f"arm torque: {worst['joint']} dominant {worst['f_tau']:.2f} Hz, "
            f"peak-peak {worst['tau_pp']:.2f} Nm, actual {worst['act_pp']:.2f} deg",
        ),
    )
    p.setFont(font(11))
    p.setPen(QColor("#444444"))
    p.drawText(
        QPointF(left, 70),
        L(
            f"蓝=指令角  橙=实际角  红=力矩  绿=帧间隔   窗口 {win:.1f}s  "
            f"dt 中位 {1000 * med_dt:.2f} ms",
            f"blue=command  orange=actual  red=torque  green=dt   window {win:.1f}s  "
            f"median dt {1000 * med_dt:.2f} ms",
        ),
    )
    p.end()
    img.save(str(png))
    print()
    print(f"图已保存：{png}")
    return 0


if __name__ == "__main__":
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    raise SystemExit(main())
