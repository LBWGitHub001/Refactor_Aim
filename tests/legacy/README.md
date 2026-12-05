# tests/ 分类目录

每个子目录内的 `*.cpp` 编成**同名**可执行文件，输出仍在 `build/tests/`（不随源码分子目录）。
约定见 `cmake/auto_executables.cmake`。

```
tests/
  rdbg/   RemoteLogger / Host 协议与证明
  algo/   感知 / 自瞄算法
  io/     IO 硬件冒烟
  ros2/   ROS2 桥
```

---

## `rdbg/` — RemoteLogger / Host

| 文件 | 说明 |
|------|------|
| `rdbg_improvement_proof.cpp` | 落盘优先、写盘吞吐、JPEG 降档体积证明 |
| `rdbg_host_proof.py` | Host RLG2 writer / LiveRecorder 洪水与稳态 |
| `multi_sender_test.cpp` | 多车协议集成 |
| `fake_robot.cpp` | 假车夹具（供 multi_sender） |
| `markers_pub_test.cpp` | Watch 3D markers |
| `tf_pub_test.cpp` | TF plot 上行 |
| `tf_pub_fake.py` | 假 TF 源（本地夹具） |

```bash
./build/tests/rdbg_improvement_proof
python3 tests/rdbg/rdbg_host_proof.py
./build/tests/multi_sender_test
```

---

## `algo/` — 感知 / 自瞄

| 文件 | 说明 |
|------|------|
| `auto_aim_test.cpp` | 视频 + 标注回放 |
| `auto_aim_debug_mpc_offline.cpp` | MPC 离线 |
| `auto_buff_test.cpp` | 能量机关 |
| `detector_video_test.cpp` | 检测器打视频 |
| `planner_test.cpp` / `planner_test_offline.cpp` | 规划器 |
| `minimum_vision_system.cpp` | 最小视觉闭环 |

---

## `io/` — 硬件冒烟

| 文件 | 说明 |
|------|------|
| `camera_*.cpp` | 工业相机 |
| `usbcamera_*.cpp` / `multi_usbcamera_test.cpp` | UVC |
| `cboard_test.cpp` | 电控板 |
| `gimbal_*.cpp` | 云台 |
| `gimbal_loopback_test.cpp` | 虚拟串口回环：Gimbal/NewGimbal 收发、5 万帧、噪声 |
| `serial_bus_loopback_test.cpp` | 虚拟串口回环：Gimbal/SerialBus 收发、三路 id、5 万帧耗时、噪声 |
| `new_gimbal_test.cpp` | NewGimbal 实车冒烟（用法同 gimbal_test） |
| `dm_test.cpp` | DM IMU |
| `fire_test.cpp` | 开火 |
| `handeye_test.cpp` | 手眼 |

不接真云台、一次跑完四组收发 + 大批量 + 噪声：

```bash
./build/tests/gimbal_loopback_test
```

PTY 假 MCU 占 master，视觉侧 `com_port` 指向 slave。假 MCU 发 `0x14`、收 `0x81`，不要把两个视觉类对插。

| 用例 | 视觉侧 | 内容 |
|------|--------|------|
| gimbal 收 | `io::Gimbal` | 已知 roll/pitch/yaw/acc/mode 的 `0x14`；`state()` / `q()` / `mode()` 对齐 |
| new 收 | `io::NewGimbal` | 同上 |
| gimbal 发 | `io::Gimbal` | `send` 后 SOF `0xFF`、id `0x81`、总长 31 |
| new 发 | `io::NewGimbal` | 与 gimbal 发逐字节相同 |
| 大批量 | 各跑一遍 | ≥5 万帧 `0x14`，同时 `send`；下行丢失 >1% 失败 |
| 噪声 | 各跑一遍 | 垃圾 / 错 id / 短帧 / 任意尾；后续有效帧仍收下 |

实车对比（yaml 里 `com_port` 为真串口）：

```bash
./build/tests/gimbal_test configs/sentry.yaml
./build/tests/new_gimbal_test configs/sentry.yaml
./build/tests/new_gimbal_test -f configs/sentry.yaml   # 开火
```

回环不过时不要拿实车当依据。

Gimbal 与 SerialBus 对比（同样不接真云台；`getGimbalState(t)` 要两帧，大批量会打印墙钟与 getter 平均耗时）：

```bash
./build/tests/serial_bus_loopback_test
```

| 用例 | 视觉侧 | 内容 |
|------|--------|------|
| gimbal 收 | `io::Gimbal` | 已知 roll/pitch/yaw/mode 的 `0x14`；`state()` / `q()` / `mode()` 对齐 |
| bus 收 | `io::SerialBus` | `getGimbalState(t)` / `getGimbalMode()` 对齐同一金标准四元数 |
| gimbal 发 / bus 发 | 各一次 | `send` 后 SOF `0xFF`、id `0x81`、总长 31；两路下行逐字节相同 |
| bus 三路 id | `io::SerialBus` | `0x14` 之间插入 `0x86` / `0x2F`；`getChassisState` / `getReferenceState` 对上 |
| gimbal 忽略非 0x14 | `io::Gimbal` | 先灌底盘/裁判帧，后续 `0x14` 仍收下且不被带偏 |
| 大批量 | 各跑一遍 | ≥5 万帧 `0x14`，穿插 `send`；下行丢失 >1% 失败；打印 `time` / `avg` / `get_avg` |
| 噪声 | 各跑一遍 | 垃圾 / 错 id / 短帧；后续有效帧仍收下。SerialBus 另测非 `0x0D` 尾字节仍过 |

---

## `ros2/` — ROS2

需 `USE_ROS2=ON`，或 `ros2_*` 在已装 rclcpp+sensor_msgs 时软启用。

| 文件 | 说明 |
|------|------|
| `publish_test.cpp` / `subscribe_test.cpp` / `topic_loop_test.cpp` | 话题环回 |
| `ros2_image_pub_test.cpp` | 图像发布 |

---

## 怎么选

| 目标 | 目录 |
|------|------|
| 弱网落盘 / 降画质 / Host 录制 | `rdbg/` 的 `*_proof` |
| 多车协议 | `rdbg/multi_sender_test` |
| 算法回归 | `algo/` |
| 外设通断 | `io/` |
| 云台线协议、无硬件 | `io/gimbal_loopback_test` |
| ROS2 | `ros2/` |

**命名**：`*_proof` 可量化证明（尽量无硬件）；`*_test` 功能/冒烟；`*_offline` 不依赖实时外设；`fake_*` 夹具。
