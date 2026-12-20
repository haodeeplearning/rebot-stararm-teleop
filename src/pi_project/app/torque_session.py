"""按「一次上下使能」为一个周期，把从臂力矩存成一张 PNG（docx/28）。

为什么不直接抓界面那块波形：`CurrentPlot` 只留 capacity 个点（默认 1200，
约 19 秒），而一次上使能往往要跑几分钟，抓下来只剩最后一小段尾巴。

所以整段数据在内存里攒着（20 Hz × 7 轴，10 分钟也才 8 万个 float），
下使能时用同一套 QPainter 画一张 1600×900 的长图：7 轴各自一格（小多图），
横轴统一是秒，纵轴各自 ± 对称 —— 两次使能的两张图并排一看就知道差在哪。

不引入 matplotlib，和 `app/plot.py` 同一个理由：只依赖 PySide6。
"""

from __future__ import annotations

import math
import os
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF

from app.plot import COLORS, LABELS

# 画图顺序固定：六轴在前、夹爪最后（和表格/日志里的顺序一致）
SERIES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")

IMAGE_W = 1600
IMAGE_H = 900
BACKGROUND = QColor("#0f172a")
PANEL_BG = QColor("#111c33")
GRID = QColor("#1e293b")
TEXT = QColor("#94a3b8")
TITLE = QColor("#e2e8f0")


def default_dir() -> Path:
    """存图目录：项目里的 `data/torque/`，`REBOT_TORQUE_DIR` 可改。"""
    override = os.environ.get("REBOT_TORQUE_DIR", "").strip()
    if override:
        return Path(override).expanduser()
    return Path(__file__).resolve().parents[1] / "data" / "torque"


def make_name(index: int, wall: float, duration: float) -> str:
    stamp = datetime.fromtimestamp(wall).strftime("%Y.%m.%d-%H%M%S")
    return f"torque-{stamp}-s{index:03d}-{duration:.0f}s.png"


class TorqueSession:
    """一次「上使能 → 下使能」期间的全部力矩采样。"""

    def __init__(
        self,
        index: int,
        started: float,
        sample_hz: float = 20.0,
        note: str = "",
    ) -> None:
        self.index = int(index)
        # started 是 perf_counter（算时长用），wall 是墙上时间（文件名/标题用）——
        # 这两个不能混：perf_counter 不是 epoch，直接拿去 fromtimestamp 会得到 1970 年。
        self.t0 = float(started)
        self.wall0 = time.time()
        self.ended: Optional[float] = None
        self.note = note
        self.t: list[float] = []
        self.series: dict[str, list[float]] = {joint: [] for joint in SERIES}
        self._interval = 1.0 / max(1.0, float(sample_hz))
        self._last_abs = 0.0

    # ------------------------------------------------------------ 采样
    @property
    def duration(self) -> float:
        end = self.ended if self.ended is not None else self._last_abs
        return max(0.0, end - self.t0)

    def add(self, when: float, sample: dict[str, float]) -> bool:
        """记一帧。返回 True = 真的收了（用来做 20 Hz 的抽稀）。"""
        if self.ended is not None:
            return False
        rel = float(when) - self.t0
        # 10% 容差：调用方是 16ms 的界面节拍，浮点累加会让「正好 50ms」变成 49.9999ms，
        # 不留余量的话 20Hz 抽稀会白丢将近一半的帧。
        if self.t and rel - self.t[-1] < self._interval * 0.9:
            return False
        self._last_abs = float(when)
        self.t.append(rel)
        for joint in SERIES:
            value = sample.get(joint)
            self.series[joint].append(math.nan if value is None else float(value))
        return True

    def finish(self, when: Optional[float] = None) -> float:
        if self.ended is None:
            self.ended = float(when) if when is not None else self._last_abs
        return self.duration

    # ------------------------------------------------------------ 统计
    def stats(self) -> dict[str, tuple[float, float]]:
        """每轴 (最低, 最高)，NaN 跳过；没有数据返回 (0,0)。"""
        out: dict[str, tuple[float, float]] = {}
        for joint in SERIES:
            values = [v for v in self.series[joint] if not math.isnan(v)]
            out[joint] = (min(values), max(values)) if values else (0.0, 0.0)
        return out

    def peak_axis(self) -> tuple[str, float]:
        """绝对值最大的那一轴 + 数值（标题里用一句话概括这次使能有多狠）。"""
        best, best_value = "", 0.0
        for joint, (low, high) in self.stats().items():
            for value in (low, high):
                if abs(value) > abs(best_value):
                    best, best_value = joint, value
        return best, best_value

    # ------------------------------------------------------------ 存图
    def render(self) -> QImage:
        image = QImage(IMAGE_W, IMAGE_H, QImage.Format.Format_RGB32)
        image.fill(BACKGROUND)
        painter = QPainter(image)
        try:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            self._draw(painter)
        finally:
            painter.end()
        return image

    def save_png(self, path: Optional[Path] = None) -> Path:
        target = Path(path) if path is not None else (
            default_dir() / make_name(self.index, self.wall0, self.duration)
        )
        target.parent.mkdir(parents=True, exist_ok=True)
        if not self.render().save(str(target), "PNG"):
            raise RuntimeError(f"写不出 PNG：{target}")
        return target

    # ------------------------------------------------------------ 绘制
    def _draw(self, painter: QPainter) -> None:
        # 字体不写死族名：跟着应用默认字体走，中文才会用系统那份 CJK 字体回退。
        # （写死 "DejaVu Sans Mono" 在 Jetson 上中文会变成方块。）
        base = QFont()
        base.setPixelSize(13)
        small = QFont(base)
        small.setPixelSize(11)
        title_font = QFont(base)
        title_font.setPixelSize(17)
        title_font.setBold(True)
        mono = base

        peak_joint, peak_value = self.peak_axis()
        samples = len(self.t)
        header = (
            f"从臂力矩 · 第 {self.index} 次上使能 · "
            f"{datetime.fromtimestamp(self.wall0):%Y-%m-%d %H:%M:%S} · "
            f"时长 {self.duration:.1f}s · {samples} 帧 · "
            f"峰值 {LABELS.get(peak_joint, peak_joint or '—')} {peak_value:+.2f} Nm"
        )
        painter.setFont(title_font)
        painter.setPen(TITLE)
        painter.drawText(QRectF(24, 10, IMAGE_W - 48, 26),
                         Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, header)

        if self.note:
            painter.setFont(small)
            painter.setPen(TEXT)
            painter.drawText(QRectF(24, 36, IMAGE_W - 48, 18),
                             Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, self.note)

        left, right, top, bottom, gap = 96, 26, 80, 34, 24
        rows = len(SERIES)
        usable = IMAGE_H - top - bottom - gap * (rows - 1)
        row_h = usable / rows
        span = max(self.duration, 0.05)
        stats = self.stats()

        if samples < 2:
            painter.setFont(title_font)
            painter.setPen(TEXT)
            painter.drawText(
                QRectF(left, top, IMAGE_W - left - right, usable),
                Qt.AlignmentFlag.AlignCenter,
                "这次使能没有采到数据（没连从臂 / 使能时间太短）",
            )
            return

        for row, joint in enumerate(SERIES):
            y_top = top + row * (row_h + gap)
            panel = QRectF(left, y_top, IMAGE_W - left - right, row_h)
            painter.fillRect(panel, PANEL_BG)

            low, high = stats[joint]
            peak = max(abs(low), abs(high), 0.05)
            limit = max(0.5, peak * 1.15)
            span_y = 2 * limit
            zero_y = panel.bottom() - (0.0 + limit) / span_y * panel.height()

            painter.setFont(small)
            painter.setPen(QPen(GRID, 1))
            for i in range(5):                       # 5 条横向网格（+limit → -limit）
                ratio = i / 4.0
                value = limit - ratio * span_y
                y = panel.top() + ratio * panel.height()
                painter.setPen(QPen(GRID, 1))
                painter.drawLine(QPointF(panel.left(), y), QPointF(panel.right(), y))
                painter.setPen(TEXT)
                # 顶/底那两条不写字：会和相邻格的刻度撞在一起
                if 0 < i < 4:
                    painter.drawText(QRectF(8, y - 8, left - 16, 16),
                                     Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                                     f"{value:+.1f}")
            painter.setPen(QPen(QColor("#475569"), 1, Qt.PenStyle.DashLine))
            painter.drawLine(QPointF(panel.left(), zero_y), QPointF(panel.right(), zero_y))

            # 时间网格（每 5 秒一条，最多 12 条，免得挤成一片）
            step = max(1.0, math.ceil(span / 12.0))
            tick = 0.0
            while tick <= span + 1e-9:
                x = panel.left() + tick / span * panel.width()
                painter.setPen(QPen(GRID, 1, Qt.PenStyle.DotLine))
                painter.drawLine(QPointF(x, panel.top()), QPointF(x, panel.bottom()))
                tick += step

            # 曲线
            colour = COLORS.get(joint, QColor("#e2e8f0"))
            polygon = QPolygonF()
            for t, value in zip(self.t, self.series[joint]):
                if math.isnan(value):
                    continue
                x = panel.left() + min(t, span) / span * panel.width()
                clipped = max(-limit, min(limit, value))
                y = panel.bottom() - (clipped + limit) / span_y * panel.height()
                polygon.append(QPointF(x, y))
            painter.setPen(QPen(colour, 1.8))
            if polygon.size() >= 2:
                painter.drawPolyline(polygon)

            # 每格标题：轴名 + 峰谷。放在这一格上方的留白里，别压在曲线上
            painter.setFont(small)
            painter.setPen(colour)
            painter.drawText(
                QRectF(panel.left() + 2, y_top - 19, panel.width() - 4, 16),
                Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                f"{LABELS.get(joint, joint)}  {low:+.2f} … {high:+.2f} Nm",
            )

        # 底部时间轴
        painter.setFont(small)
        painter.setPen(TEXT)
        axis_y = IMAGE_H - bottom + 6
        step = max(1.0, math.ceil(span / 12.0))
        tick = 0.0
        while tick <= span + 1e-9:
            x = left + tick / span * (IMAGE_W - left - right)
            painter.drawText(QRectF(x - 26, axis_y, 52, 16),
                             Qt.AlignmentFlag.AlignCenter, f"{tick:.0f}s")
            tick += step
