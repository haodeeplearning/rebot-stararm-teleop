"""主臂 → 从臂 的关节映射（**绝对式**：主臂角度直接换算成从臂目标角，再钳位）。

和以前的增量式有什么区别
------------------------
增量式（stage30 之前）：

    raw = follower0 + sign * (leader_连续角 - leader0)      # 只跟「动了多少」

绝对式（本阶段）：

    raw = offset + sign * leader_连续角                      # 直接跟「现在多少」
    target = clamp(raw, 限位+2°)                             # 超出行程就钳住

好处：从臂**在数学上不可能被命令到限位之外**，而且误差有界（不再累积漂移）。
代价：主臂行程比从臂长的那几根会出现**死区**（主臂走到头，从臂停在限位）。
      以 `config/leader_limits.json` 的实测值和 reBot 官方限位算：
      J2 15.8°、J3 86.5°、J4 18.4°；J1/J5/J6 是从臂富余，没有死区。

三条必须守住的规矩
------------------
1. **±180 分支**：主臂回读是 (-180, 180] 归一化的（`starapp/backend.py:_normalize_deg`），
   而 J3 的真实行程是 -267.8 ~ -1.4 —— 物理上在 -250° 时读数是 +110°。增量式里只算差值，
   整圈会约掉；绝对式里它就是两个完全不同的目标。所以在 `engage()` 那一刻必须用
   实测区间把读数「折回」到正确的那一圈（`fit_into`）。每轴行程都 < 360°，解唯一。
2. **接合不许跳**：`engage()` 只把目标钉在当前从臂指令角，之后由 `step()` 按
   `max_speed` 走到绝对目标（`main.py` 把它设成 300°/s，和发送线程的插值上限一致）。
   真正的「不许跳」靠**调用方**：`unified.py` 的两条接合路径（点上使能 / 每拍自动接合）
   都会先比姿态，差超过 2° 就弹窗让你按 30°/s 对齐，然后才接合。
   这里不再做「接合后 30°/s 滑行」的慢速阶段 —— 实测那样会在「接合后立刻掰主臂」时
   把跟随压在 30°/s（追不上手的位移，只能等超时），手感反而更差。
3. **超范围要钳位，不要丢帧**：丢帧会让「回到范围内」的那一刻出现一个等于整个超程量的
   阶跃；钳位天然连续。

其他保留的东西（都对从臂失控有用，别删）：
* 坏帧丢弃：展开后单拍跳变 > GLITCH_DEG 就当坏帧，这一拍该轴原地不动；
* 下发前强制限幅：`safe_range()` = 物理极限向内收 LIMIT_MARGIN_DEG，最后一刀；
* 夹爪仍是绝对式量程映射（0~112.7° → 0~71.5 mm），逻辑没变。
"""

from __future__ import annotations

import json
import threading
from pathlib import Path

try:                      # 探针：PROBE=1 时才有内容，关掉时等于一次 `if`
    import probe
except Exception:         # 探针永远不许影响主程序
    probe = None

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

# ---------------------------------------------------------------- 主臂行程（±180 折回用）
LIMITS_FILE = Path(__file__).resolve().parent.parent / "config" / "leader_limits.json"

# 只在实测文件缺失时兜底。⚠ 这是 ROS2 URDF 的值，J2/J3 的分支会判错
# （URDF 说 J3 是 -180~0，实测是 -267.8~-1.4），所以正式运行必须带 leader_limits.json。
LEADER_LIMITS = {
    "joint1": (-130.06, 130.06),
    "joint2": (0.0, 179.91),
    "joint3": (-179.91, 0.0),
    "joint4": (-89.95, 126.05),
    "joint5": (-60.0, 60.0),
    "joint6": (-179.91, 179.91),
}


def load_leader_range(path: Path | None = None) -> tuple[dict[str, tuple[float, float]], bool]:
    """读主臂每轴的实测行程（`raw_min_deg`/`raw_max_deg`，退化用 min/max）。

    返回 (区间表, 是否用到了实测文件)。坏数据逐轴退回兜底值，绝不让界面因此起不来。
    """
    fallback = {joint: LEADER_LIMITS[joint] for joint in JOINTS}
    target = Path(path) if path is not None else LIMITS_FILE
    try:
        data = json.loads(target.read_text(encoding="utf-8-sig"))
    except Exception:  # noqa: BLE001
        return fallback, False
    blobs = data.get("joints") if isinstance(data, dict) else None
    if not isinstance(blobs, dict):
        return fallback, False
    result = dict(fallback)
    for joint in JOINTS:
        item = blobs.get(joint)
        if not isinstance(item, dict):
            continue
        try:
            low = float(item.get("raw_min_deg", item["min_deg"]))
            high = float(item.get("raw_max_deg", item["max_deg"]))
        except (KeyError, TypeError, ValueError):
            continue
        if not (low < high) or (high - low) < 2.0 or abs(low) > 400.0 or abs(high) > 400.0:
            continue
        if (high - low) >= 360.0:      # 满圈就失去「折回」的唯一性，不敢用
            continue
        result[joint] = (low, high)
    return result, True


LEADER_RANGE, LEADER_RANGE_MEASURED = load_leader_range()


def _fit_scores(value: float, low: float, high: float) -> list[tuple[float, int, float]]:
    """把 value 加减整圈，按「落在区间内优先、其次别乱转圈」排序。

    返回 [(cost, turns, candidate)]。cost=0 表示这个候选落在主臂实测区间里。
    """
    scored = []
    for turns in (-1, 0, 1):
        candidate = float(value) + 360.0 * turns
        if low <= candidate <= high:
            cost = 0.0
        else:
            cost = min(abs(candidate - low), abs(candidate - high))
        scored.append((cost, turns, candidate))
    # 代价相同时优先不动（turns=0）：宁可承认「量程可能不准」，也不要凭空转一圈
    scored.sort(key=lambda item: (item[0], abs(item[1])))
    return scored


def fit_into(value: float, low: float, high: float) -> float:
    """把 ±180 归一化的读数挑到 [low, high] 这一圈上。

    * 有候选落在区间内 → 用它（每轴行程 < 360°，所以最多一个，解唯一）；
    * **没有**候选落在区间内 → **原样返回**。这种情况说明读数超出了实测行程
      （量程不准、或者舵机被掰到了量程外），此时「猜一个圈」的风险远大于收益：
      猜错就是 360° 的方向反了。原样返回，让后面的钳位去兜。
    """
    cost, _, candidate = _fit_scores(value, low, high)[0]
    return candidate if cost <= 0.0 else float(value)


# ---------------------------------------------------------------- 从臂
# 从臂（reBot B601-RS）URDF 限位（度）：统一从 follower.LIMITS 取，避免两处不一致
from .follower import LIMITS as _FOLLOWER_LIMIT_LIST

FOLLOWER_LIMITS = {joint: _FOLLOWER_LIMIT_LIST[i] for i, joint in enumerate(JOINTS)}

# 两臂方向不一致的轴（由两个 URDF 的世界系关节轴点积推出来，可在界面里逐个反转）
SIGN = {
    "joint1": 1.0,
    "joint2": 1.0,
    "joint3": -1.0,
    "joint4": -1.0,
    "joint5": -1.0,
    "joint6": 1.0,
}

GRIPPER_MAX_M = 0.0715    # 从臂夹爪最大开口（米）——和界面/URDF 的 71.5mm 对齐
LEADER_GRIPPER_RANGE = (0.0, 112.7)   # 主臂夹爪实际行程（度），来自 starapp backend

# ---------------------------------------------------------------- 折返点与安全限幅
# 主臂角度是 ±180 归一化的（backend._normalize_deg）。关节用到行程尽头时读数会整圈翻：
# J2 的 +179.9 → -180.0、J3 的 -179.9 → +180.0、J6 两端都会。
# 跨折返点要按上一拍补/减 360；展开之后单拍还剩一个「假跳变」的量级：人手在 100Hz
# 控制周期里不可能动 90°，所以超过这个值就当坏帧整拍丢掉（目标原地保持）。
GLITCH_DEG = 90.0

# 下发前再收一道：从臂物理极限往里缩 2°，任何情况下都不把贴边/超限的目标交给 CAN。
# 这是最后一道防线 —— 绝对式下它同时是「死区里停在哪」的答案。
LIMIT_MARGIN_DEG = 2.0

# 接合后的对齐限速（°/s）已经不在映射器里做了 —— 见上面第 2 条。
# 保留这个常量是因为「设置初始位置 / 对齐主臂姿态」那条路（calibrate.CAL_SPEED）
# 用的就是 30°/s，写在这里只是让两个地方能对得上。


def safe_range(joint: str) -> tuple[float, float]:
    """从臂该关节**允许下发**的区间（物理极限向内收 LIMIT_MARGIN_DEG）。"""
    low, high = FOLLOWER_LIMITS[joint]
    return low + LIMIT_MARGIN_DEG, high - LIMIT_MARGIN_DEG


class Mapper:
    def __init__(self, scale: float = 1.0, margin: float = 3.0, max_speed: float = 220.0) -> None:
        # scale 在绝对式里不再参与运算（保留只为兼容工具脚本的构造参数）
        self.scale = scale
        self.margin = margin
        self.max_speed = max_speed
        self.engaged = False
        # 绝对式：目标 = offset + sign × 主臂连续角。
        # offset 现在恒为 0（和 initial_follower_pose 的换算一致）；留成字典是为了
        # 以后真出现「两臂零点不对应」时只改数据、不改逻辑。
        self.offset = {joint: 0.0 for joint in JOINTS}
        self._leader0 = {joint: 0.0 for joint in JOINTS}
        self._follower0 = {joint: 0.0 for joint in JOINTS}
        self._target = {joint: 0.0 for joint in JOINTS}
        # 主臂读数的「上一拍」（已经展开成连续角）：跨 ±180 折返点时靠它补整圈
        self._leader_prev = {joint: 0.0 for joint in JOINTS}
        self._gripper = 0.0
        self.clamped: set[str] = set()       # 这一拍目标被钳住的轴（死区里是正常状态）
        self.glitches: set[str] = set()      # 这一拍因为跳变过大被丢掉的轴
        self.sign = dict(SIGN)
        # step() 在控制线程里跑，engage()/disengage()/reset() 由 GUI 线程（切模式、
        # 接合、恢复）调用。锁住这几件事，避免 step 读到「重建到一半」的参考系。
        self._lock = threading.RLock()

    # ---------------------------------------------------------------- 接合
    def engage(self, leader: dict[str, float], follower: dict[str, float]) -> None:
        """接合：把主臂读数挑到正确的那一圈，目标**先钉在当前从臂指令角**（不跳）。

        之后 `step()` 按 `max_speed` 把目标走到绝对映射值。正常情况下两台已经对齐
        （调用方检查过），这一步只差 2° 以内，一拍就走完。
        """
        with self._lock:
            self._leader0 = {
                joint: fit_into(float(leader.get(joint, 0.0)), *LEADER_RANGE[joint])
                for joint in JOINTS
            }
            self._leader_prev = dict(self._leader0)
            self._follower0 = {joint: float(follower.get(joint, 0.0)) for joint in JOINTS}
            # 接合本身不动任何设备：目标就是当前指令角。绝对目标由 step() 限速追上去。
            self._target = dict(self._follower0)
            self._gripper = self._gripper_from_leader(float(leader.get("joint7_left", 0.0)))
            self.engaged = True
            self.clamped.clear()
            self.glitches.clear()

    def disengage(self) -> None:
        with self._lock:
            self.engaged = False

    # ---------------------------------------------------------------- 绝对目标
    def _absolute_goals(self) -> dict[str, float]:
        """主臂连续角 → 从臂目标角（已钳进 safe_range）。不加锁，调用方持锁。"""
        goals: dict[str, float] = {}
        for joint in JOINTS:
            raw = self.offset[joint] + self.sign[joint] * self._leader_prev[joint]
            safe_low, safe_high = safe_range(joint)
            goals[joint] = max(safe_low, min(safe_high, raw))
        return goals

    def absolute_target(self, joint: str) -> float:
        """该轴此刻的绝对映射目标（钳位后）。诊断/测试用。"""
        with self._lock:
            return self._absolute_goals()[joint]

    @staticmethod
    def _gripper_from_leader(angle: float) -> float:
        lo, hi = LEADER_GRIPPER_RANGE
        fraction = max(0.0, min(1.0, (angle - lo) / (hi - lo)))
        return fraction * GRIPPER_MAX_M

    # ---------------------------------------------------------------- 一拍
    def step(self, leader: dict[str, float], dt: float) -> dict[str, float]:
        """返回从臂目标：joint1..6（度）+ gripper（米）。"""
        if probe is not None:
            probe.tick("B_mapper_step")          # 秒表 B：相邻两次映射的间隔
        with self._lock:
            if not self.engaged:
                return {**self._target, "gripper": self._gripper}

            dt = max(dt, 1e-3)
            self.clamped.clear()
            self.glitches.clear()

            # ① 展开：主臂读数是 ±180 归一化的，跨过折返点会整圈翻。
            #    按上一拍补/减 360，得到连续角（绝对式下这是「坐标」，不能省）。
            for joint in JOINTS:
                reading = float(leader.get(joint, 0.0))
                delta_step = reading - self._leader_prev[joint]
                if delta_step > 180.0:
                    delta_step -= 360.0
                elif delta_step < -180.0:
                    delta_step += 360.0
                # ② 防呆：展开之后还这么大，就是坏帧或真跳变 —— 这一拍该轴不动，别跟。
                #    （人手在 100Hz 里动不了 90°，而 48V 的臂跟错一次就是事故）
                if abs(delta_step) > GLITCH_DEG:
                    self.glitches.add(joint)
                    continue
                self._leader_prev[joint] += delta_step

            # ③ 绝对目标 + 钳位 + 限速
            goals = self._absolute_goals()
            max_step = self.max_speed * dt
            for joint in JOINTS:
                if joint in self.glitches:
                    continue                     # 坏帧：这一拍目标原地保持
                goal = goals[joint]
                safe_low, safe_high = safe_range(joint)
                if goal <= safe_low or goal >= safe_high:
                    # 死区里是正常状态（主臂走到头，从臂停在限位），不是故障
                    self.clamped.add(joint)
                previous = self._target[joint]
                move = max(-max_step, min(max_step, goal - previous))
                # 限速之后再过一次限幅：接合时目标可能贴着边，这一拍就把它收进来
                self._target[joint] = max(safe_low, min(safe_high, previous + move))

            if "joint7_left" in leader:
                target_gripper = self._gripper_from_leader(leader["joint7_left"])
                # 只留 0.1s 的斜坡（约 500mm/s）防止主臂跳变直接甩到从臂；
                # 跟随模式下界面不再二次限速，所以这就是全部延迟
                max_gripper_step = GRIPPER_MAX_M * dt / 0.1
                delta_g = max(-max_gripper_step, min(max_gripper_step, target_gripper - self._gripper))
                self._gripper += delta_g
            # 主臂夹爪不在线（比如舵机拆下来检修）时数据里没有这个键：
            # 夹爪目标**原地保持**，绝不因为「读不到」就把它拉到 0（那会夹死）。
            # 六轴不受影响，照常跟随。

            return {**self._target, "gripper": self._gripper}

    # ---------------------------------------------------------------- 方向 / 状态
    def set_sign(self, joint: str, value: float) -> None:
        with self._lock:
            self.sign[joint] = value
            self._leader0 = dict(self._leader_prev)   # 换方向后原参考作废

    def load_signs(self, path) -> None:
        path = Path(path)
        if not path.exists():
            return
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception:
            return
        for joint, value in data.items():
            if joint in self.sign:
                self.sign[joint] = float(value)

    def save_signs(self, path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.sign, ensure_ascii=False, indent=2), encoding="utf-8")

    def reset(self) -> None:
        with self._lock:
            self.engaged = False
            self._target = {joint: 0.0 for joint in JOINTS}
            self._leader_prev = {joint: 0.0 for joint in JOINTS}
            self._gripper = 0.0
            self.clamped.clear()
            self.glitches.clear()
