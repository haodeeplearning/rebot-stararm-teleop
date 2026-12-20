"""实时电流波形图（纯 QPainter 绘制，不依赖第三方绘图库）。"""

from __future__ import annotations

from collections import deque
import time

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

# 7 个通道的固定颜色，尽量和 3D 里的连杆配色区分开
COLORS = {
    "joint1": QColor(239, 68, 68),
    "joint2": QColor(249, 115, 22),
    "joint3": QColor(234, 179, 8),
    "joint4": QColor(34, 197, 94),
    "joint5": QColor(56, 189, 248),
    "joint6": QColor(139, 92, 246),
    "joint7_left": QColor(236, 72, 153),
    "gripper": QColor(236, 72, 153),
}

LABELS = {
    "joint1": "J1",
    "joint2": "J2",
    "joint3": "J3",
    "joint4": "J4",
    "joint5": "J5",
    "joint6": "J6",
    "joint7_left": "夹爪",
    "gripper": "夹爪",
}


class CurrentPlot(QWidget):
    """环形缓冲 + 折线图。y 轴单位 mA（或 Nm），x 轴是最近 N 个采样点。

    signed=True：y 轴以 0 为中心，正负对称（力矩是矢量的分量，会有负数）。
    signed=False：y 轴从 0 往上（电流正常都是正的）。
    """

    def __init__(
        self,
        capacity: int = 1200,
        unit: str = "mA",
        min_max: float = 1000.0,
        signed: bool = False,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self._capacity = capacity
        self.unit = unit
        self.min_max = min_max
        self.signed = signed
        self._buffers: dict[str, deque[float]] = {}
        self._visible: set[str] = set()
        self._paused = False
        self._last_draw = 0.0
        self._min_redraw_s = 0.08
        self.setMinimumHeight(180)

    # ------------------------------------------------------------ 数据接口
    def add_sample(self, currents: dict[str, float]) -> None:
        if self._paused:
            return
        for joint, value in currents.items():
            buf = self._buffers.setdefault(joint, deque(maxlen=self._capacity))
            buf.append(float(value))
        self._visible |= set(currents)
        now = time.perf_counter()
        if self.isVisible() and (now - self._last_draw >= self._min_redraw_s):
            self.update()

    def clear(self) -> None:
        for buf in self._buffers.values():
            buf.clear()
        self.update()

    def set_paused(self, paused: bool) -> None:
        self._paused = paused

    @property
    def paused(self) -> bool:
        return self._paused

    def set_visible_joints(self, joints: set[str]) -> None:
        self._visible = set(joints)
        self.update()

    def latest(self) -> dict[str, float]:
        return {
            joint: (buf[-1] if buf else 0.0)
            for joint, buf in self._buffers.items()
        }

    # ------------------------------------------------------------ 绘制
    def _y_range(self) -> tuple[float, float]:
        """返回 (下界, 上界)。力矩这种矢量量用正负对称轴。"""
        peak = 0.0
        for joint in self._visible:
            buf = self._buffers.get(joint)
            if buf:
                peak = max(peak, abs(min(buf)), abs(max(buf)))
        step = 1.0 if self.min_max < 10 else (500.0 if self.min_max >= 1000 else 0.5)

        def _round_up(value: float) -> float:
            if value <= 0:
                return step
            return (int(value / step) + 1) * step

        hi = max(self.min_max, _round_up(peak * 1.15))
        if self.signed:
            return -hi, hi
        return 0.0, hi

    def paintEvent(self, event) -> None:  # noqa: N802
        self._last_draw = time.perf_counter()
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#0f172a"))

        left, right, top, bottom = 56, 132, 12, 26
        plot = QRectF(left, top, self.width() - left - right, self.height() - top - bottom)
        if plot.width() < 40 or plot.height() < 40:
            return

        y_lo, y_hi = self._y_range()
        span_y = max(y_hi - y_lo, 1e-6)
        small = QFont(self.font())
        small.setPointSizeF(max(7.5, self.font().pointSizeF() - 1.5))

        # 网格 + y 轴刻度
        painter.setFont(small)
        grid_pen = QPen(QColor("#1e293b"), 1)
        text_color = QColor("#94a3b8")
        for i in range(5):
            ratio = i / 4.0
            value = y_lo + ratio * span_y
            y = plot.bottom() - ratio * plot.height()
            painter.setPen(grid_pen)
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            painter.setPen(text_color)
            label = f"{value:+.1f}" if self.signed else f"{value:.0f}"
            painter.drawText(
                QRectF(2, y - 8, left - 8, 16),
                Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                label,
            )

        # 力矩的零线（力有方向，零线必须看得见）
        if self.signed:
            zero_y = plot.bottom() - (0.0 - y_lo) / span_y * plot.height()
            painter.setPen(QPen(QColor("#475569"), 1, Qt.PenStyle.DashLine))
            painter.drawLine(QPointF(plot.left(), zero_y), QPointF(plot.right(), zero_y))

        # 折线
        total = max((len(buf) for buf in self._buffers.values()), default=0)
        if total < 2:
            painter.setPen(QColor("#64748b"))
            painter.drawText(plot, Qt.AlignmentFlag.AlignCenter, "等待数据（连接设备后自动刷新）")
            return

        span = max(total, 2)
        plot_l = plot.left()
        plot_w = plot.width()
        plot_b = plot.bottom()
        plot_h = plot.height()
        inv_span = plot_w / (span - 1)
        inv_y = plot_h / span_y
        buckets = min(140, max(1, int(plot_w) // 4))
        for joint in sorted(self._visible):
            buf = self._buffers.get(joint)
            if not buf or len(buf) < 2:
                continue
            pen = QPen(COLORS.get(joint, QColor("#e2e8f0")), 1.6)
            painter.setPen(pen)
            pts = list(buf)
            n = len(pts)
            offset = span - n
            poly_pts: list[QPointF] = []
            if n <= buckets * 2:
                for i, value in enumerate(pts):
                    x = plot_l + (offset + i) * inv_span
                    clipped = y_lo if value < y_lo else (y_hi if value > y_hi else value)
                    y = plot_b - (clipped - y_lo) * inv_y
                    poly_pts.append(QPointF(x, y))
            else:
                for b in range(buckets):
                    s = b * n // buckets
                    e = (b + 1) * n // buckets
                    if e <= s:
                        continue
                    lo_i = s
                    hi_i = s
                    lo_v = pts[s]
                    hi_v = lo_v
                    for idx in range(s + 1, e):
                        v = pts[idx]
                        if v < lo_v:
                            lo_v = v
                            lo_i = idx
                        if v > hi_v:
                            hi_v = v
                            hi_i = idx
                    pairs = ((lo_i, lo_v), (hi_i, hi_v)) if lo_i <= hi_i else ((hi_i, hi_v), (lo_i, lo_v))
                    for idx, value in pairs:
                        x = plot_l + (offset + idx) * inv_span
                        clipped = y_lo if value < y_lo else (y_hi if value > y_hi else value)
                        y = plot_b - (clipped - y_lo) * inv_y
                        poly_pts.append(QPointF(x, y))
            painter.drawPolyline(QPolygonF(poly_pts))

        # 右侧图例（带当前值）
        legend_x = plot.right() + 10
        row = 16
        y = top + 2
        for joint in sorted(self._visible):
            buf = self._buffers.get(joint)
            value = buf[-1] if buf else 0.0
            painter.setPen(QPen(COLORS.get(joint, QColor("#e2e8f0")), 2))
            painter.drawLine(QPointF(legend_x, y + 6), QPointF(legend_x + 14, y + 6))
            painter.setPen(QColor("#e2e8f0"))
            painter.drawText(
                QRectF(legend_x + 18, y - 2, right - 24, row),
                Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                f"{LABELS.get(joint, joint)} {value:+.2f}" if self.signed
                else f"{LABELS.get(joint, joint)} {value:.0f}",
            )
            y += row

        # x 轴说明
        painter.setPen(text_color)
        painter.drawText(
            QRectF(plot.left(), plot.bottom() + 4, plot.width(), 16),
            Qt.AlignmentFlag.AlignLeft,
            f"最近 {span} 个采样点（约 {span * 0.06:.0f} 秒）",
        )
