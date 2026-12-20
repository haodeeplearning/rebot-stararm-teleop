# reBot 遥操作上位机（Jetson Xavier NX / 香橙派 通用）

Star Arm（主臂，UART 总线舵机）→ 上位机 → reBot B601-RS（从臂，CAN）的关节空间遥操作，
带 reBot 3D 模型实时同步。

当前阶段：**主臂读数 + 映射 + 3D 跟随**（从臂 CAN 输出还没接）。

## 一、拷到板子上

在**电脑**上执行（把整个 rebot_teleop 目录传过去）：

```bash
scp -r rebot_teleop 用户名@板子IP:~/
```

或者先解压 `rebot_teleop.zip`。

## 二、一键装依赖

```bash
cd ~/rebot_teleop
bash setup.sh
```

`setup.sh` 会：
1. 建 `.venv` 虚拟环境
2. 装 numpy / pyserial / fashionstar-uart-sdk
3. 按 Python 版本装 PySide6（3.8 → 6.6.3.1，3.9+ → 最新）
4. 写 udev 规则，让 `/dev/ttyUSB*` 权限为 0666

## 三、运行

```bash
./启动reBot.sh
```

默认行为：真机模式 → 自动找串口（`/dev/ttyUSB*`、`/dev/ttyACM*`）→ 连接主臂 → 自动接合。

带参数运行：

```bash
./启动reBot.sh --real --port /dev/ttyUSB0 --engage
./启动reBot.sh                      # 仿真模式
./启动reBot.sh --screenshot /tmp/a.png   # 截图后退出（调试用）
```

## 四、Jetson 上的注意事项

| 事项 | 说明 |
|---|---|
| 系统 | JetPack 5（Ubuntu 20.04 / Python 3.8）或 JetPack 6（22.04 / 3.10）都行 |
| 图形 | 必须在**桌面会话**里运行（`DISPLAY=:0`），SSH 直接跑需要 `XAUTHORITY` |
| GPU | Jetson 有 NVIDIA 桌面级 OpenGL，Qt 的 QOpenGLWidget 会直接走 GPU，比香橙派快得多 |
| 串口 | Jetson 40-pin 上接 USB 转串口，认成 `/dev/ttyUSB0`；用 udev 规则免 sudo |
| 依赖 | 不要用 `apt install python3-pyside6`（版本太老），用 pip 装 |

## 五、性能参数（可调）

`app/main_window.py` 里：

| 参数 | 默认 | 说明 |
|---|---|---|
| `self.timer.start(33)` | 33 ms | UI 刷新 ~30Hz |
| `LeaderReader(..., hz=25)` | 25 Hz | 主臂采样率，越高越跟手，但 SDK 是忙等，吃 CPU |
| `update_pose` 里 `< 0.05` | 20 fps | 重绘上限 |

Jetson 上 GPU 强，可以把重绘上限提高到 30~60fps、采样率提到 50Hz。

## 六、目录结构

```
rebot_teleop/
├── main.py              Qt 主程序（含 --real/--port/--engage/--screenshot）
├── setup.sh             一键装依赖
├── 启动reBot.sh          一键启动
├── app/
│   ├── leader.py        主臂读取（阻尼模式 + 高速采样 + 角速度）
│   ├── mapper.py        相对 1:1 映射（J3 取反、限位、限速）
│   ├── model.py         URDF + 正解 + STL
│   └── glview.py        OpenGL 3D 渲染
└── assets/rebot_rs/     reBot RS 的 URDF + 网格
```

## 七、还没做

- 从臂 CAN 输出（现在只驱动 3D 模型）
- 看门狗 / 急停联锁
- 碰撞检测（reBot URDF 和网格已就位，可直接复用之前的 OBB 方案）
