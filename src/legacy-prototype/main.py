"""reBot B601-RS 关节控制上位机（PySide6）。

界面来自 untitled.ui（已重排），六轴滑块 ↔ 角度输入框双向联动；
右上角总开关即「上使能 / 下使能」，下使能后所有调节控件禁用。
"""

from __future__ import annotations

import os
import sys

from PySide6.QtCore import Qt, QThread, QTimer, Signal, Slot
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QApplication,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QAbstractItemView,
)

import ui_untitled
from arm_controller import (
    JOINT_NAMES,
    LIMITS_DEG,
    NUM_JOINTS,
    ArmController,
)

TICK_DEG = 0.1  # 滑块最小步进（度）
OVERSHOOT_DEG = 5.0  # 实际角超出软限位多少度判定为异常
MAX_TEMP_C = 75.0  # 电机 MOS 温度上限（℃）
STYLE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "style.qss")

PCAN_CHANNELS = (("can0", "PCAN-USB 通道1", 0x51), ("can1", "PCAN-USB 通道2", 0x52))


def pcan_channel_available(channel: str):
    """Windows 下用 PCANBasic 探测该通道是否真的接着硬件。

    返回 True/False；非 Windows、没有 PCANBasic.dll 时返回 None（不判断）。
    """
    if sys.platform != "win32":
        return None
    index = {name: handle for name, _, handle in PCAN_CHANNELS}.get(channel)
    if index is None:
        return None
    try:
        import ctypes

        dll = ctypes.WinDLL("PCANBasic.dll")
        handle = ctypes.c_ushort(index)
        result = dll.CAN_Initialize(
            handle, ctypes.c_ushort(0x001C), ctypes.c_uint(0),
            ctypes.c_ushort(0), ctypes.c_ushort(0),
        )
        if result == 0:
            dll.CAN_Uninitialize(handle)
            return True
        return False
    except Exception:
        return None


class Worker(QThread):
    """在工作线程里执行阻塞操作（连接 / 使能），避免界面卡死。"""

    result = Signal(bool, str)

    def __init__(self, fn, parent=None):
        super().__init__(parent)
        self._fn = fn

    def run(self) -> None:  # noqa: D401
        try:
            message = self._fn() or ""
            self.result.emit(True, str(message))
        except Exception as exc:  # noqa: BLE001
            self.result.emit(False, str(exc))


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.ui = ui_untitled.Ui_MainWindow()
        self.ui.setupUi(self)

        self.controller = ArmController()
        self.spins = [
            getattr(self.ui, f"spin_j{i + 1}") for i in range(NUM_JOINTS)
        ]
        self.sliders = [
            getattr(self.ui, f"slider_j{i + 1}") for i in range(NUM_JOINTS)
        ]

        self._connected = False
        self._enabled = False
        self._worker = None
        self._syncing = False
        self._stopping = False

        self._setup_joints()
        self._setup_ports()
        self._connect_signals()
        self._apply_state()

        self._poll = QTimer(self)
        self._poll.setInterval(200)
        self._poll.timeout.connect(self._refresh_positions)
        self._poll.start()

        self.ui.statusbar.showMessage("请选择接口并点击「确认接口」")

    # ------------------------------------------------------------------ 初始化
    def _setup_joints(self) -> None:
        self.ui.grid_joints.setColumnStretch(2, 1)
        for i in range(NUM_JOINTS):
            low, high = LIMITS_DEG[i]
            spin = self.spins[i]
            slider = self.sliders[i]
            spin.setDecimals(2)
            spin.setSingleStep(0.5)
            spin.setRange(low, high)
            spin.setValue(0.0)
            spin.setKeyboardTracking(False)
            slider.setRange(0, int(round((high - low) / TICK_DEG)))
            slider.setValue(int(round((0.0 - low) / TICK_DEG)))
            slider.setTracking(True)

    def _setup_ports(self) -> None:
        self.ui.list_ports.setSelectionMode(
            QAbstractItemView.SelectionMode.ExtendedSelection
        )
        self._refresh_ports()

    def _connect_signals(self) -> None:
        for i in range(NUM_JOINTS):
            self.sliders[i].valueChanged.connect(
                lambda value, idx=i: self._on_slider(idx, value)
            )
            self.spins[i].valueChanged.connect(
                lambda value, idx=i: self._on_spin(idx, value)
            )
        self.ui.btn_enable.clicked.connect(self._on_enable_clicked)
        self.ui.btn_refresh.clicked.connect(self._refresh_ports)
        self.ui.btn_confirm_port.clicked.connect(self._on_confirm_port)
        self.ui.btn_zero.clicked.connect(self._on_zero_clicked)

    # ------------------------------------------------------------------ 联动
    def _on_slider(self, index: int, value: int) -> None:
        if self._syncing:
            return
        low, _ = LIMITS_DEG[index]
        deg = low + value * TICK_DEG
        self._syncing = True
        try:
            self.spins[index].setValue(deg)
        finally:
            self._syncing = False
        self._push_targets()

    def _on_spin(self, index: int, deg: float) -> None:
        if self._syncing:
            return
        low, _ = LIMITS_DEG[index]
        self._syncing = True
        try:
            self.sliders[index].setValue(int(round((deg - low) / TICK_DEG)))
        finally:
            self._syncing = False
        self._push_targets()

    def _push_targets(self) -> None:
        if not (self._connected and self._enabled):
            return
        values = [spin.value() for spin in self.spins]
        try:
            self.controller.set_targets_deg(values)
        except Exception as exc:  # noqa: BLE001
            self.ui.statusbar.showMessage(f"下发失败：{exc}")

    def _set_joint_values(self, values, clamp_to_limits: bool = True) -> None:
        """把角度写回界面。

        clamp_to_limits=False 时允许输入框显示超出量程的原始回读值（例如还没校准零点
        时的 102°/245°），此时滑块夹到量程两端，但输入框显示真实角度。
        """
        self._syncing = True
        try:
            for i, value in enumerate(values):
                low, high = LIMITS_DEG[i]
                spin = self.spins[i]
                if clamp_to_limits:
                    spin.setRange(low, high)
                else:
                    spin.setRange(min(low, float(value)), max(high, float(value)))
                spin.setValue(float(value))

                slider = self.sliders[i]
                ratio = (min(max(float(value), low), high) - low) / TICK_DEG
                slider.setValue(int(round(ratio)))
        finally:
            self._syncing = False

    # ------------------------------------------------------------------ 接口
    def _refresh_ports(self) -> None:
        self.ui.list_ports.clear()
        entries = []  # (显示文本, 是否可选)

        try:
            from PySide6.QtSerialPort import QSerialPortInfo

            for info in QSerialPortInfo.availablePorts():
                label = info.portName()
                if info.description():
                    label += f"  ({info.description()})"
                entries.append((label, True))
        except Exception:
            pass

        # PCAN 通道（Windows 上 can0/can1 映射到 PCAN_USBBUS1/2），顺带探测有没有硬件
        for channel, human, _handle in PCAN_CHANNELS:
            available = pcan_channel_available(channel)
            if available is False:
                entries.append((f"{channel}  ({human}, 1 Mbit/s) — 未检测到设备", False))
            else:
                entries.append((f"{channel}  ({human}, 1 Mbit/s)", True))

        for text, selectable in entries:
            item = QListWidgetItem(text)
            flags = item.flags() | Qt.ItemFlag.ItemIsSelectable
            if not selectable:
                flags &= ~Qt.ItemFlag.ItemIsEnabled
                flags &= ~Qt.ItemFlag.ItemIsSelectable
            item.setFlags(flags)
            self.ui.list_ports.addItem(item)

        ready = sum(1 for _, ok in entries if ok)
        self.ui.statusbar.showMessage(f"已刷新接口：{ready} 个可用，灰色为未接硬件")

    def _on_confirm_port(self) -> None:
        if self._connected:
            return
        selected = self.ui.list_ports.selectedItems()
        if not selected:
            QMessageBox.warning(self, "提示", "请先在列表里选择接口（可多选）。")
            return

        channels = [item.text().split()[0] for item in selected]
        channel = channels[0]
        simulate = self.ui.chk_sim.isChecked()

        self.ui.btn_confirm_port.setEnabled(False)
        self.ui.btn_refresh.setEnabled(False)
        self.ui.list_ports.setEnabled(False)
        self.ui.statusbar.showMessage(f"正在连接 {channel} ...")

        def job() -> str:
            self.controller.connect(channel, simulate=simulate)
            return channel

        self._run_worker(job, self._on_connected)

    def _on_connected(self, ok: bool, message: str) -> None:
        if not ok:
            self.ui.btn_confirm_port.setEnabled(True)
            self.ui.btn_refresh.setEnabled(True)
            self.ui.list_ports.setEnabled(True)
            self.ui.statusbar.showMessage("连接失败")
            QMessageBox.critical(self, "连接失败", message)
            return

        self._connected = True
        mode = "模拟" if self.controller.is_simulated else "真实"
        detail = ""
        if not self.controller.is_simulated:
            detail = f"，{self.controller.responding_motors}/6 电机响应"
        self.ui.statusbar.showMessage(f"已连接 {message}（{mode}模式{detail}），请上使能")
        self._apply_state()

        warning = self.controller.connect_warning
        if warning:
            self.ui.statusbar.showMessage("已连接，但未收到完整电机反馈（详见弹窗）")
            QMessageBox.warning(self, "已连接，但没收到完整反馈", warning)

        # 连上后立刻把读到的角度填进输入框
        self._refresh_positions()

    # ------------------------------------------------------------------ 使能
    def _on_enable_clicked(self) -> None:
        if not self._connected:
            self._uncheck_enable()
            QMessageBox.warning(self, "提示", "请先选择并确认接口。")
            return

        if self.ui.btn_enable.isChecked():
            positions = self.controller.get_positions_deg()
            if positions is None:
                answer = QMessageBox.question(
                    self,
                    "确认上使能",
                    "当前读不到关节实际角度。\n\n"
                    "如果刚才徒手摆动过机械臂，界面显示的角度可能和真实姿态不一致；"
                    "上使能时会按界面角度对齐，机械臂可能突然动作。\n\n仍要继续吗？",
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                    QMessageBox.StandardButton.No,
                )
                if answer != QMessageBox.StandardButton.Yes:
                    self._uncheck_enable()
                    return
            else:
                out_of_range = [
                    (i, value)
                    for i, value in enumerate(positions)
                    if not (LIMITS_DEG[i][0] - 1.0 <= value <= LIMITS_DEG[i][1] + 1.0)
                ]
                if out_of_range:
                    detail = "、".join(f"J{i + 1}={value:+.1f}°" for i, value in out_of_range)
                    QMessageBox.critical(
                        self,
                        "角度超出量程，已阻止使能",
                        f"当前关节角超出配置量程：{detail}\n\n"
                        "通常是电机零位还没校准，或量程配置不对。\n"
                        "直接使能会把目标钳到限位，机械臂可能突然动作。\n\n"
                        "请先把机械臂摆到零位姿态，运行 tools\\zero_joints.py 校准零点；\n"
                        "或按实际机械行程修正 arm_controller.py 里的 LIMITS_DEG。",
                    )
                    self._uncheck_enable()
                    return
            self.ui.btn_enable.setEnabled(False)
            self.ui.statusbar.showMessage("正在上使能 ...")
            self._run_worker(self.controller.enable, self._on_enable_result)
        else:
            self.controller.disable()
            self._enabled = False
            self._apply_state()
            self.ui.statusbar.showMessage("已下使能，所有调节已禁用")

    def _on_enable_result(self, ok: bool, message: str) -> None:
        self.ui.btn_enable.setEnabled(True)
        if not ok:
            self._uncheck_enable()
            self._enabled = False
            self._apply_state()
            self.ui.statusbar.showMessage("上使能失败")
            QMessageBox.critical(self, "上使能失败", message)
            return

        self._enabled = True
        self._apply_state()
        self._set_joint_values(self.controller.get_targets_deg())
        self.ui.statusbar.showMessage("已上使能：机械臂进入准备状态，可拖动滑块")

    def _uncheck_enable(self) -> None:
        self.ui.btn_enable.blockSignals(True)
        self.ui.btn_enable.setChecked(False)
        self.ui.btn_enable.blockSignals(False)

    # ------------------------------------------------------------------ 校准
    def _on_zero_clicked(self) -> None:
        if not self._connected or self._enabled:
            return
        answer = QMessageBox.question(
            self,
            "确认校准零点",
            "请先把机械臂摆到机械零位（各关节对齐限位/刻度），并保持不动。\n\n"
            "确认后会把当前姿态写成电机零位，之后读到的角度以此处为 0°。\n\n"
            "确定当前姿态就是零位吗？",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return

        self.ui.btn_zero.setEnabled(False)
        self.ui.statusbar.showMessage("正在写入零点 ...")
        self._run_worker(self.controller.zero_positions, self._on_zero_result)

    def _on_zero_result(self, ok: bool, message: str) -> None:
        self.ui.btn_zero.setEnabled(self._connected and not self._enabled)
        if not ok:
            self.ui.statusbar.showMessage("零点写入失败")
            QMessageBox.critical(self, "校准失败", message)
            return
        positions = self.controller.get_positions_deg()
        if positions is not None:
            self._set_joint_values(positions, clamp_to_limits=False)
        self.ui.statusbar.showMessage("零点已写入，界面已按新零点刷新")

    # ------------------------------------------------------------------ 状态
    def _apply_state(self) -> None:
        self.ui.btn_enable.setEnabled(self._connected)
        self.ui.btn_enable.setChecked(self._enabled)
        self.ui.btn_enable.setText("下使能" if self._enabled else "上使能")
        self._restyle(self.ui.btn_enable, "on" if self._enabled else "off")

        for widget in self.spins + self.sliders:
            widget.setEnabled(self._enabled)

        for widget in (
            self.ui.list_ports,
            self.ui.btn_refresh,
            self.ui.btn_confirm_port,
            self.ui.chk_sim,
        ):
            widget.setEnabled(not self._connected)

        self.ui.btn_zero.setEnabled(self._connected and not self._enabled)

        if self._enabled:
            self._set_pill("已使能", "on")
        elif self._connected:
            self._set_pill("已连接", "ready")
        else:
            self._set_pill("未连接", "off")

    def _set_pill(self, text: str, state: str) -> None:
        self.ui.label_status.setText(text)
        self._restyle(self.ui.label_status, state)

    @staticmethod
    def _restyle(widget, state: str) -> None:
        """切换 QSS 里 [state="..."] 选择器用的动态属性。"""
        widget.setProperty("state", state)
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    def _refresh_positions(self) -> None:
        if not self._connected:
            return
        positions = self.controller.get_positions_deg()
        if positions is None:
            if self._enabled:
                self.ui.statusbar.showMessage("已使能（读不到位置回读）")
            else:
                self.ui.statusbar.showMessage(
                    "已连接（读不到位置回读）：徒手摆臂后界面不会跟随，重新上使能前请确认角度"
                )
            return

        if not self._enabled:
            # 下使能状态：界面跟随实际角度（徒手摆臂能同步）；
            # 允许显示超量程的原始值，方便判断零点是否没校准
            self._set_joint_values(positions, clamp_to_limits=False)
            out_of_range = [
                (i, value)
                for i, value in enumerate(positions)
                if not (LIMITS_DEG[i][0] - 1.0 <= value <= LIMITS_DEG[i][1] + 1.0)
            ]
            if out_of_range:
                detail = "、".join(f"J{i + 1}={value:+.1f}°" for i, value in out_of_range)
                self.ui.statusbar.showMessage(
                    f"角度超出量程：{detail} —— 电机零位可能未校准，可用「校准零点」"
                )
            else:
                self.ui.statusbar.showMessage("下使能中：界面跟随当前关节角（可徒手摆动）")
        else:
            text = "  ".join(
                f"{JOINT_NAMES[i]}:{positions[i]:+.1f}°" for i in range(NUM_JOINTS)
            )
            temperature_text = ""
            temps = self.controller.get_temperatures()
            if temps:
                temperature_text = "  |  " + " ".join(f"{t:.0f}℃" for t in temps)
            self.ui.statusbar.showMessage(f"实际角  {text}{temperature_text}")

            overshoot = [
                (i, value)
                for i, value in enumerate(positions)
                if value < LIMITS_DEG[i][0] - OVERSHOOT_DEG
                or value > LIMITS_DEG[i][1] + OVERSHOOT_DEG
            ]
            if overshoot:
                detail = "、".join(f"J{i + 1}={value:+.1f}°" for i, value in overshoot)
                self._safe_stop(f"实际角超出软限位：{detail}")
                return

            if temps and max(temps) >= MAX_TEMP_C:
                self._safe_stop(f"电机温度过高：{max(temps):.0f}℃（上限 {MAX_TEMP_C:.0f}℃）")

    def _safe_stop(self, reason: str) -> None:
        """安全保护：立即下使能并提示。"""
        if self._stopping:
            return
        self._stopping = True
        try:
            self.controller.disable()
            self._enabled = False
            self._uncheck_enable()
            self._apply_state()
            self.ui.statusbar.showMessage("已自动下使能：" + reason)
            QMessageBox.critical(
                self,
                "安全保护：已自动下使能",
                reason + "\n\n已自动下使能，请检查机械臂后重新上使能。",
            )
        finally:
            self._stopping = False

    # ------------------------------------------------------------------ 线程
    def _run_worker(self, fn, on_done) -> None:
        worker = Worker(fn, self)
        self._worker = worker

        def handle(ok: bool, message: str) -> None:
            on_done(ok, message)
            self._worker = None

        worker.result.connect(handle)
        worker.start()

    # ------------------------------------------------------------------ 退出
    def closeEvent(self, event) -> None:  # noqa: N802
        try:
            self.controller.disconnect()
        finally:
            super().closeEvent(event)


def main() -> int:
    app = QApplication(sys.argv)
    app.setFont(QFont("Microsoft YaHei UI", 10))
    try:
        with open(STYLE_PATH, encoding="utf-8") as fh:
            app.setStyleSheet(fh.read())
    except OSError:
        pass
    window = MainWindow()
    screen = app.primaryScreen()
    if screen is not None:
        avail = screen.availableGeometry()
        width = min(980, max(760, avail.width() - 40))
        height = min(640, max(520, avail.height() - 60))
        window.resize(width, height)
        window.move(
            avail.x() + (avail.width() - width) // 2,
            avail.y() + (avail.height() - height) // 2,
        )
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
