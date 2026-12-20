# tests

离线回归脚本，**不需要硬件**（串口 / CAN 都不碰），用项目自带的 Python 跑：

```bat
env\python310\python.exe tests\stage17\test_stararm_initial_pose.py
env\python310\python.exe tests\stage17\test_starapp_initial_pose.py
env\python310\python.exe tests\stage17\test_unified_layout.py
env\python310\python.exe tests\stage17\test_unified_flows.py
env\python310\python.exe tests\stage17\test_unified_manual.py
```

| 脚本 | 覆盖 |
|---|---|
| `test_stararm_initial_pose.py` | 单臂版：设置 / 恢复 / 归零 / 掉电保持 / J2 ±180 折返 |
| `test_starapp_initial_pose.py` | 统一界面里的 Star Arm 面板（`with_3d=False/True`）+ 共用文件路径 |
| `test_unified_layout.py` | 两个选择器、两个大按钮、四个 3D/监控格子同时存在、控制区按对象切换、共用初始位置、跟随仿真（拖 Star Arm → reBot 跟 12°） |
| `test_unified_flows.py` | 仿真里跑「恢复初始位置 / 全部归零 / 记录后立即跟随」，断言两台都到位且归零不改文件 |
| `test_unified_manual.py` | 「连接」按钮真的接到入口（刷新前后）、上使能不会自动连 CAN、恢复/归零的计划三态（off/enable/ready）、只连一台时只动那一台、只动从臂恢复、主臂跟随免「设置初始位置」（自动接合 + 离开再回来重新对齐）、上使能前的主从姿态一致性判定、状态文本与仿真/真机一致 |
| `test_absolute_mapping.py`（stage33） | **绝对式映射**：±180 折回（J3 +110° → −250°）、六轴目标恒在安全区间、J3 死区顶住与回程、跨折返点每拍 ≤ 限速、接合第一拍不跳、接合门（姿态不一致不接合且只弹一次）、`initial_follower_pose` 用 `safe_range` |
| `test_leader_hz_and_torque.py`（stage34） | **回读节拍实验台 + 力矩存图**：四档 25/50/100/200 与夹取、`leader_hz()` 上限 200、读预算 6ms 地板（200 Hz 故意超周期）、`set_hz()` 热改不重连、起线程按界面档位、`TorqueSession` 20Hz 抽稀与峰谷统计、PNG 1600×900 落盘、主窗口「上使能开段 / 下使能落图 / 关窗兜底」、**假后端实测四档节拍（25→24、50→48、100→92、200→177 Hz，单调递增）**、采样走从臂 20Hz 回调而不是界面节拍 |
| `probe_geometry.py` | 诊断用：打印当前窗口下左栏 / 3D 的实际宽度（**旧脚本，引用了已删除的 `tabs` 属性，会失败**，不是回归） |

约定：
- 所有脚本用 `QT_QPA_PLATFORM=offscreen` + `REBOT_NO_GL=1`，不会弹窗、不会碰串口；
- **stdout 重定向到文件时先 `set PYTHONIOENCODING=utf-8`**：中文 Windows 默认用 GBK 编码
  管道输出，脚本里的 `↔ ± ⚠ −` 会抛 `UnicodeEncodeError`（看起来像测试失败，其实是打印失败）；
- 会写文件的脚本都写到 `%TEMP%` 下的临时目录，**不碰** `src/stararm/config/initial_pose.json`；
- 断言失败就非 0 退出，可以直接接在 CI / 一键脚本后面。
