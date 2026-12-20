"""两个状态机：**定义初始位置**（cal）和 **回归初始位置**（home）。

初始位置 = 点「定义初始位置」那一刻两台机械臂的姿态：
- 主臂：那一刻的七轴读数（`config/leader_zero.json` 的 `angles`）
- 从臂：和主臂**相同的关节角**（按 `SIGN` 对齐方向、按 URDF 限位夹紧），
  存在同一个文件的 `follower` 里。这就是「把现在的状态发给从臂，让从臂也摆成一样的姿态」。

「定义初始位置」：
1. 主臂平时就在阻尼模式（掰得动），人把它摆到想要的位置
2. 点按钮 → 采下主臂七轴 + 算出从臂对应的初始位置 → 写文件
3. 从臂逐轴走到那个初始位置：一次只动一根轴，速度固定 30°/s
4. 被挡住 / 超时的轴记录下来，整轮走完再重试，最多 3 轮；
   还过不去 → 「定义失败」，从臂**保持当前姿态**（不下使能，48V 的臂不会掉）
5. 到位后接合映射，直接进入跟随

「回归初始位置」：从臂先回它的初始位置，然后主臂自己逐轴走回主臂初始位置，
松手落稳 1.2s 后再接合映射。

主臂为什么不在「定义初始位置」时自己动：主臂一旦切到位置保持，最后总要切回阻尼，
重力会让 J2 这类重轴沉一下，从臂跟着沉 —— 就是以前「校准完 J2 掉了一下」的来源。
定义初始位置全程主臂留在阻尼（人手扶着），采的就是手摆的位置，没有这一跳。
"""

from __future__ import annotations

from .mapper import JOINTS

CAL_SPEED = 30.0        # 校准/归零期间所有轴的速度（°/s）——写死，不让界面改
MOVE_TOL = 0.4          # 从臂认为“到位”的角度误差
LEADER_TOL = 2.0        # 主臂舵机回差大，2° 以内就算回到 0 位
AXIS_TIMEOUT = 10.0     # 单根轴超时
TOTAL_TIMEOUT = 360.0   # 整套流程超时
PASSES = 3              # 被挡住的轴重试轮数
FAIL_TOL = 2.0          # 走完所有轮次还差这么多 → 判失败
FAIL_TOL_MM = 3.0       # 夹爪按 mm 算
SETTLE_TIME = 1.2       # 主臂松手后等它落稳的时间
LEADER_CUR_WARN = 1500.0       # 主臂自己动时电流偏大（点名，不中止）
LEADER_CUR_ABORT = 3500.0      # 持续超过判为顶死
LEADER_CUR_ABORT_HOLD = 1.5    # 秒

FOLLOWER_ORDER = ["gripper"] + list(reversed(JOINTS))          # 夹爪 → J6 … J1
LEADER_ORDER = ["joint7_left"] + list(reversed(JOINTS))        # 夹爪 → J6 … J1

NAMES = {
    "joint1": "J1",
    "joint2": "J2",
    "joint3": "J3",
    "joint4": "J4",
    "joint5": "J5",
    "joint6": "J6",
    "joint7_left": "夹爪",
    "gripper": "夹爪",
}


def _name(joint: str) -> str:
    return NAMES.get(joint, joint)


class Calibrator:
    """状态机：主窗口每帧调用 tick(dt)。"""

    def __init__(self, ui) -> None:
        self.ui = ui
        self.state = "idle"
        self.kind = "cal"          # "cal"=定义初始位置 / "home"=回归初始位置
        self.t = 0.0
        self.total_t = 0.0
        self.hint = ""
        self.log: list[str] = []
        # 从臂
        self._queue: list[str] = []
        self._index = 0
        self._pass = 1
        self._stuck: dict[str, float] = {}
        self._cfail: list[str] = []
        self._goal: dict[str, float] = {}     # 从臂每根轴的初始位置（度）
        self._gripper_goal = 0.0              # 从臂夹爪初始开口（mm）
        # 主臂
        self._lqueue: list[str] = []
        self._lindex = 0
        self._lpass = 1
        self._lstuck: dict[str, float] = {}
        self._lfail: list[str] = []
        self._ltarget: dict[str, float] = {}
        self._gtarget: dict[str, float] = {}   # 这次要回到的主臂七轴目标（度）
        self._llast: dict[str, float] = {}
        self._lstill = 0.0
        self._lnext_send = 0.0
        self._leader_enabled = False
        self._speed_backup: dict[str, float] | None = None
        self._gripper_speed_backup = 0.0
        self._lpeak: dict[str, float] = {}
        self._lcur_hot: dict[str, float] = {}
        self._lwarned: set[str] = set()
        # 只动从臂（主臂没参与）：结束时既不回主臂、也不接合映射
        self._follower_only = False
        self._note = ""

    # ------------------------------------------------------------------ 对外
    @property
    def active(self) -> bool:
        return self.state != "idle"

    @property
    def label(self) -> str:
        return "恢复初始位置" if self.kind == "home" else "设置初始位置"

    @property
    def zero_all(self) -> bool:
        return self.kind == "home"

    @property
    def leader_holding(self) -> bool:
        """主臂此刻是不是被「位置保持」抓着（抓着的时候人掰不动）。"""
        return bool(self._leader_enabled)

    def start(self, pose: dict[str, float] | None = None,
              gripper_mm: float | None = None,
              follower_only: bool = False,
              note: str = "") -> str:
        """定义初始位置：主臂姿态已经采好，这里把从臂送到对应的初始位置。

        pose = 从臂六轴初始位置（度）；不给就用界面记着的那组。
        follower_only=True：主臂没参与（没连接 / 没上使能），只把从臂摆过去，
        结束时也不接合映射 —— 单臂「恢复初始位置 / 全部归零」用这条路。
        """
        ui = self.ui
        if self.active:
            return f"{self.label}已经在进行中"
        if not follower_only:
            if not ui.leader_ready():
                return "请先连接主臂（Star Arm）"
            if ui.reader is not None and not getattr(ui.reader, "ok", False):
                return "主臂当前没有数据：先确认 UC-01 串口和 12V 电源正常"
        if pose:
            self._goal = {joint: float(pose.get(joint, 0.0)) for joint in JOINTS}
        else:
            self._goal = {joint: float(ui.follower_zero(joint)) for joint in JOINTS}
        self._gripper_goal = float(
            ui.follower_zero("gripper") if gripper_mm is None else gripper_mm
        )
        self.kind = "cal"        # 先定好，power_follower_on 的日志才不会写错名字
        reason = ui.power_follower_on(self.label)
        if reason:
            return reason
        self._prepare_run("cal")
        self._follower_only = bool(follower_only)
        self._note = note
        self._queue = list(FOLLOWER_ORDER)
        if ui.reader is not None:
            ui.reader.set_hz(25.0)      # 下发+回读，降频减轻 CH340 负担
        self._force_cal_speed()
        self.hint = f"从臂逐轴走到初始位置（{CAL_SPEED:.0f}°/s，碰到障碍重试 {PASSES} 轮）"
        self._set("home_follower")
        return ""

    def start_home(self, leader: dict[str, float] | None = None,
                   follower: dict[str, float] | None = None) -> str:
        """回归初始位置：从臂先回初始位置，然后主臂自己走回主臂初始位置。

        leader / follower 不给就用共用文件里记的那组；
        「全部归零」直接传全 0（主臂回舵机 0°，从臂回关节 0°）。
        """
        ui = self.ui
        if self.active:
            return f"{self.label}已经在进行中"
        if ui.reader is None:
            return "恢复初始位置要动主臂，请先连接主臂（Star Arm）"
        if not getattr(ui.reader, "ok", False):
            return "主臂当前没有数据：先确认 UC-01 串口和 12V 电源正常"
        goal_source = follower or {}
        self._goal = {
            joint: float(goal_source.get(joint, ui.follower_zero(joint))) for joint in JOINTS
        }
        self._gripper_goal = float(goal_source.get("gripper", ui.follower_zero("gripper")))
        target_source = leader or {}
        self._gtarget = {
            joint: float(target_source.get(joint, ui.leader_zero(joint)))
            for joint in LEADER_ORDER
        }
        self.kind = "home"
        reason = ui.power_follower_on(self.label)
        if reason:
            return reason
        self._prepare_run("home")
        self._queue = list(FOLLOWER_ORDER)
        self._lqueue = list(LEADER_ORDER)
        if ui.reader is not None:
            ui.reader.set_hz(25.0)
        self._force_cal_speed()
        self.hint = f"1/2 从臂逐轴回初始位置（{CAL_SPEED:.0f}°/s）"
        self._set("home_follower")
        return ""

    def _prepare_run(self, kind: str) -> None:
        """两种流程共用的清场：队列、日志、超时、映射都归零。"""
        ui = self.ui
        self.kind = kind
        self.log.clear()
        self._index = 0
        self._pass = 1
        self._stuck.clear()
        self._cfail = []
        self._queue = []
        self._lqueue = []
        self._lindex = 0
        self._lpass = 1
        self._lstuck.clear()
        self._lfail = []
        self._leader_enabled = False
        self._lpeak.clear()
        self._lcur_hot.clear()
        self._lwarned.clear()
        self._speed_backup = None
        self._gripper_speed_backup = 0.0
        self._follower_only = False
        self._note = ""
        ui.cal_result = ""
        ui.calibrated = False
        ui.mapper.disengage()
        self.total_t = 0.0

    def _force_cal_speed(self) -> None:
        """校准期间所有轴 30°/s：备份界面设定再写死，结束后恢复。"""
        ui = self.ui
        self._speed_backup = dict(ui.speeds)
        self._gripper_speed_backup = ui.gripper_speed
        for joint in JOINTS:
            ui.speeds[joint] = CAL_SPEED
            spin = ui.speed_spins.get(joint)
            if spin is not None:
                spin.blockSignals(True)
                spin.setValue(int(CAL_SPEED))
                spin.blockSignals(False)
        ui.gripper_speed = CAL_SPEED
        ui.gripper_speed_spin.blockSignals(True)
        ui.gripper_speed_spin.setValue(int(CAL_SPEED))
        ui.gripper_speed_spin.blockSignals(False)

    def abort(self, reason: str) -> None:
        self._restore()
        self._leader_damping()
        self.ui.calibrated = False
        self.ui.mapper.disengage()
        self.ui.cal_result = f"⚠ {self.label}中止：{reason}"
        self.hint = ""
        self._set("abort")
        print(f"{self.label}中止：{reason}", flush=True)

    def fail(self, reason: str) -> None:
        """判失败：从臂原地保持（不下使能），等用户排障后重来。"""
        self._restore()
        self._leader_damping()
        self.ui.calibrated = False
        self.ui.mapper.disengage()
        self.ui.cal_result = (
            f"❌ {self.label}失败：{reason}"
            "　从臂保持当前姿态（没下使能，不会掉）；排除障碍后再点一次"
        )
        self.hint = ""
        self._set("fail")
        print(f"{self.label}失败：{reason}", flush=True)

    def tick(self, dt: float) -> None:
        self.t += dt
        self.total_t += dt
        if self.total_t > TOTAL_TIMEOUT:
            self.abort(f"{self.label}总时长超时（{TOTAL_TIMEOUT:.0f}s）")
            return
        handler = getattr(self, f"_st_{self.state}", None)
        if handler is not None:
            handler(dt)

    # ------------------------------------------------------------------ 工具
    def _set(self, state: str) -> None:
        self.state = state
        self.t = 0.0
        self._llast = {}
        self._lstill = 0.0
        self._lnext_send = 0.0

    def _restore(self) -> None:
        ui = self.ui
        if self._speed_backup is not None:
            for joint, value in self._speed_backup.items():
                ui.speeds[joint] = value
                spin = ui.speed_spins.get(joint)
                if spin is not None:
                    spin.blockSignals(True)
                    spin.setValue(int(value))
                    spin.blockSignals(False)
            self._speed_backup = None
        if self._gripper_speed_backup:
            ui.gripper_speed = self._gripper_speed_backup
            ui.gripper_speed_spin.blockSignals(True)
            ui.gripper_speed_spin.setValue(int(self._gripper_speed_backup))
            ui.gripper_speed_spin.blockSignals(False)
        if ui.reader is not None:
            ui.reader.set_hz(80.0)

    # ------------------------------------------------------------ 从臂逐轴回零
    def _st_home_follower(self, dt: float) -> None:
        ui = self.ui
        if self._index >= len(self._queue):
            if self._pass < PASSES and self._stuck:
                first = list(self._stuck)
                self._pass += 1
                self._queue = first
                self._stuck.clear()
                self._index = 0
                self.hint = (
                    f"第 {self._pass}/{PASSES} 轮：重试被挡住的 "
                    + "、".join(_name(j) for j in first)
                )
                self._set("home_follower")
                return
            self._finish_follower()
            return

        joint = self._queue[self._index]
        # 只动这一根，其余冻结
        goal = float(self._goal.get(joint, 0.0))
        for name in JOINTS:
            ui.follower_target[name] = goal if name == joint else ui.follower_cmd[name]
            ui.user_target[name] = ui.follower_target[name]

        if joint == "gripper":
            ui.gripper_target = self._gripper_goal
            ui.gripper_user_target = self._gripper_goal
            if abs(ui.gripper_cmd - self._gripper_goal) < 0.3:
                self.log.append(f"从臂 夹爪 到初始位置 {self._gripper_goal:.1f}mm")
                self._advance_follower()
                return
            if self.t > AXIS_TIMEOUT:
                self._stuck["gripper"] = ui.gripper_cmd
                self._pin_gripper()
                self.log.append(
                    f"从臂 夹爪 卡在 {ui.gripper_cmd:.1f}mm（目标 {self._gripper_goal:.1f}mm）"
                )
                self._advance_follower()
            return

        wall = ui._wall_target(joint, goal)
        if abs(wall - goal) > 0.5:
            self._stuck[joint] = ui.follower_cmd[joint]
            self._pin_joint(joint)
            self.log.append(
                f"从臂 {joint} 被挡，停在 {ui.follower_cmd[joint]:+.1f}°（目标 {goal:+.1f}°）"
            )
            self._advance_follower()
            return
        if abs(ui.follower_cmd[joint] - goal) < MOVE_TOL:
            self.log.append(f"从臂 {joint} 到初始位置 {goal:+.1f}°")
            self._advance_follower()
            return
        if self.t > AXIS_TIMEOUT:
            self._stuck[joint] = ui.follower_cmd[joint]
            self._pin_joint(joint)
            self.log.append(
                f"从臂 {joint} 超时，停在 {ui.follower_cmd[joint]:+.1f}°（目标 {goal:+.1f}°）"
            )
            self._advance_follower()

    def _pin_joint(self, joint: str) -> None:
        """被挡/超时的轴：目标钉在当前位置，别让它一边「被挡」一边继续往目标爬。"""
        ui = self.ui
        ui.follower_target[joint] = ui.follower_cmd[joint]
        ui.user_target[joint] = ui.follower_cmd[joint]

    def _pin_gripper(self) -> None:
        ui = self.ui
        ui.gripper_target = ui.gripper_cmd
        ui.gripper_user_target = ui.gripper_cmd

    def _advance_follower(self) -> None:
        self._index += 1
        self._set("home_follower")

    def _follower_fails(self) -> list[str]:
        """走完所有轮次还差得远的轴 —— 这些才是真失败。"""
        ui = self.ui
        bad = []
        for joint in FOLLOWER_ORDER:
            if joint == "gripper":
                value = abs(ui.gripper_cmd - self._gripper_goal)
                limit = FAIL_TOL_MM
            else:
                value = abs(ui.follower_cmd[joint] - float(self._goal.get(joint, 0.0)))
                limit = FAIL_TOL
            if value > limit:
                bad.append(joint)
        return bad

    def _finish_follower(self) -> None:
        ui = self.ui
        fatal = self._follower_fails()
        self._cfail = list(self._stuck) or fatal
        if fatal:
            parts = []
            for joint in fatal:
                if joint == "gripper":
                    parts.append(f"夹爪停在 {ui.gripper_cmd:.1f}mm")
                else:
                    parts.append(
                        f"{_name(joint)} 停在 {ui.follower_cmd[joint]:+.1f}°"
                        f"（初始位置 {float(self._goal.get(joint, 0.0)):+.1f}°）"
                    )
            self.log.append("从臂到不了初始位置：" + "；".join(parts))
            self.fail("从臂 " + "、".join(parts) + f"（{PASSES} 轮都没过去）")
            return
        self.log.append("从臂到初始位置结束")
        if self.kind == "home":
            self.hint = "2/2 主臂逐轴回初始位置（它会自己动，请松手）"
            self._set("leader_prep")
        elif self._follower_only:
            # 主臂没参与：到这儿就结束，不接合映射（没有主臂可跟）
            self._restore()
            self.ui.cal_result = (
                f"✅ {self._note or '从臂已到位'}（{CAL_SPEED:.0f}°/s）"
            )
            self.hint = ""
            print(f"只动从臂：{self._note or '已到位'}", flush=True)
            self._set("finish")
        else:
            self.hint = "接合映射"
            self._set("engage")

    # ------------------------------------------------------------ 主臂逐轴回零
    def _st_leader_prep(self, dt: float) -> None:
        if self.t > 0.3:
            ui = self.ui
            leader = getattr(ui.reader, "leader", None)
            raw = ui._leader_raw_angles()
            if not raw:
                self.abort("读不到主臂角度（串口没数据）")
                return
            if leader is None:
                self.abort("主臂对象不存在")
                return
            try:
                leader.enable_torque()
                self._leader_enabled = True
                print("[cal] 主臂进入位置模式（目标=当前角度，不会跳）", flush=True)
            except Exception as exc:
                self.abort(f"主臂使能失败：{exc}")
                return
            # 目标用舵机空间的角，不是展开角（展开角会让舵机多转一圈）
            self._ltarget = {joint: raw.get(joint, 0.0) for joint in LEADER_ORDER}
            self._set("home_leader")

    def _st_home_leader(self, dt: float) -> None:
        ui = self.ui
        leader = getattr(ui.reader, "leader", None)
        if leader is None:
            # 串口被断开 / reader 被换掉了：这时候没有主臂可动，说清楚为什么
            self.abort(
                "主臂对象不存在（串口连接被断开？）—— 重新「连接主臂」后再试"
            )
            return
        if not self._leader_enabled:
            # 兜底：任何原因丢了位置模式，就地重新使能（目标=当前角度，不会跳），
            # 绝不因为一个内部标志位就把整套流程中止掉
            try:
                leader.enable_torque()
                self._leader_enabled = True
                print("[cal] 主臂重新使能（位置模式）后继续", flush=True)
            except Exception as exc:
                self.abort(f"主臂重新使能失败：{exc}")
                return

        if self._lindex >= len(self._lqueue):
            if self._lpass < PASSES and self._lstuck:
                first = list(self._lstuck)
                self._lpass += 1
                self._lqueue = first
                self._lstuck.clear()
                self._lindex = 0
                self.hint = (
                    f"主臂第 {self._lpass}/{PASSES} 轮：重试 "
                    + "、".join(_name(j) for j in first)
                )
                print(f"[cal] 主臂第 {self._lpass}/{PASSES} 轮重试：{first}", flush=True)
                self._set("home_leader")
                return
            self._finish_leader()
            return

        joint = self._lqueue[self._lindex]
        # 舵机空间角度：下发/比较都用它，±180 折返点上也不会突然多转一圈
        angles = ui._leader_raw_angles()
        if not angles:
            self.abort("主臂读数中断")
            return
        current = angles.get(joint, 0.0)

        # 只把这一根的目标设成「初始位置」，其它轴保持当前角度（原地不动）
        for name in LEADER_ORDER:
            if name != joint:
                self._ltarget[name] = angles.get(name, 0.0)
        self._ltarget[joint] = self._gtarget.get(joint, 0.0)

        if self.t >= self._lnext_send:
            try:
                leader.send_targets(dict(self._ltarget), speed_dps=CAL_SPEED)
            except Exception as exc:
                self.abort(f"主臂下发失败：{exc}")
                return
            self._lnext_send = self.t + 1.0
            print(
                f"[cal] 主臂 {_name(joint)}：{current:+.1f}° → 初始位置 "
                f"{self._gtarget.get(joint, 0.0):+.1f}°（{CAL_SPEED:.0f}°/s）",
                flush=True,
            )

        # 电流看门狗：自己动的时候电流一直顶在高位 = 真堵住了
        cur = abs(ui._leader_current(joint))
        self._lpeak[joint] = max(self._lpeak.get(joint, 0.0), cur)
        if self._lpeak[joint] > LEADER_CUR_WARN and joint not in self._lwarned:
            self._lwarned.add(joint)
            self.log.append(f"主臂 {joint} 电流 {self._lpeak[joint]:.0f}mA 偏大（正在使劲）")
        if self._lpeak[joint] > LEADER_CUR_ABORT:
            self._lcur_hot[joint] = self._lcur_hot.get(joint, 0.0) + dt
            if self._lcur_hot[joint] > LEADER_CUR_ABORT_HOLD:
                self.abort(
                    f"{_name(joint)} 电流 {self._lpeak[joint]:.0f}mA 持续超过 "
                    f"{LEADER_CUR_ABORT:.0f}mA，疑似顶死，已停止"
                )
                return
        else:
            self._lcur_hot[joint] = 0.0

        moved = abs(current - self._llast.get(joint, current))
        self._llast = {joint: current}
        self._lstill = self._lstill + dt if moved < 0.12 else 0.0

        if abs(current - self._gtarget.get(joint, 0.0)) < LEADER_TOL and self.t > 0.4:
            self.log.append(f"主臂 {joint} 到初始位置")
            print(f"[cal] 主臂 {_name(joint)} 到位 {current:+.1f}°", flush=True)
            self._advance_leader()
            return
        # 停住不动：到机械极限或被挡住，记录后继续下一根
        if self._lstill > SETTLE_TIME and self.t > 1.0:
            if abs(current - self._gtarget.get(joint, 0.0)) > LEADER_TOL:
                self._lstuck[joint] = current
            self.log.append(f"主臂 {joint} 停在 {current:+.1f}°")
            print(f"[cal] 主臂 {_name(joint)} 停住 {current:+.1f}°（可能到限位/被挡）", flush=True)
            self._advance_leader()
            return
        if self.t > AXIS_TIMEOUT:
            if abs(current - self._gtarget.get(joint, 0.0)) > LEADER_TOL:
                self._lstuck[joint] = current
            self.log.append(f"主臂 {joint} 超时，停在 {current:+.1f}°")
            print(f"[cal] 主臂 {_name(joint)} 超时 {current:+.1f}°", flush=True)
            self._advance_leader()

    def _advance_leader(self) -> None:
        self._lindex += 1
        self._set("home_leader")

    def _finish_leader(self) -> None:
        ui = self.ui
        raw = ui._leader_raw_angles()
        self._lfail = [
            joint for joint in LEADER_ORDER
            if abs(float(raw.get(joint, 0.0)) - self._gtarget.get(joint, 0.0)) > LEADER_TOL
        ]
        self.log.append("主臂回初始位置结束")
        self._set("settle")

    # ------------------------------------------------------------ 接合映射
    def _st_settle(self, dt: float) -> None:
        """主臂松手后等它落稳，再建立映射，免得「刚接合就被自重带着走」。"""
        if self.t < SETTLE_TIME:
            return
        self._leader_damping()
        self._set("engage")

    def _st_engage(self, dt: float) -> None:
        """以「主臂此刻姿态 ↔ 从臂当前位置」为零点接合映射。"""
        if self.t < 0.3:
            return
        ui = self.ui
        ui.mapper.reset()
        ui.mapper.engage(ui._leader_angles(), ui.follower_cmd)
        ui.calibrated = True
        self._restore()
        notice = []
        if self._cfail:
            notice.append("从臂 " + "、".join(_name(j) for j in self._cfail))
        if self._lfail:
            notice.append("主臂 " + "、".join(_name(j) for j in self._lfail))
        tail = ""
        if notice:
            tail = "（未到初始位置：" + "；".join(notice) + "，已按当前姿态对齐）"
        what = "恢复初始位置完成" if self.kind == "home" else "初始位置已设置"
        tip = (
            "两臂都回到了初始位置"
            if self.kind == "home"
            else "主臂姿态已记成初始位置，从臂已摆成同样的姿态"
        )
        if self._note:
            # 统一界面会说明这次到底做了什么（恢复 / 归零 / 只动从臂）
            ui.cal_result = (
                f"✅ {self._note}（{CAL_SPEED:.0f}°/s）{tail}　现在可以手掰主臂跟随"
            )
        else:
            ui.cal_result = (
                f"✅ {what}：{tip}（{CAL_SPEED:.0f}°/s）{tail}　现在可以手掰主臂跟随"
            )
        self.hint = ""
        ui.on_follow_engaged()
        print(f"{self._note or what}：{'；'.join(self.log[-4:])}", flush=True)
        self._set("finish")

    def _leader_damping(self) -> None:
        ui = self.ui
        leader = getattr(ui.reader, "leader", None)
        if leader is not None and self._leader_enabled:
            try:
                leader.set_damping()
            except Exception:
                pass
        self._leader_enabled = False

    # ------------------------------------------------------------------ 收尾
    def _st_finish(self, dt: float) -> None:
        if self.t > 0.2:
            self._set("idle")

    def _st_abort(self, dt: float) -> None:
        if self.t > 0.1:
            self._set("idle")

    def _st_fail(self, dt: float) -> None:
        if self.t > 0.1:
            self._set("idle")

    def _st_idle(self, dt: float) -> None:
        pass
