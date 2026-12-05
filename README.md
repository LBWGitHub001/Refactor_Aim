# auto_aim

RoboMaster 机载自瞄。用 [TacT](library/TacT) 装配计算图，用 [OmniScope](library/OmniScope) 做遥测调试。

从 [`auto_aim_`](../auto_aim_) 重构：**算法公式不改**；采集 / 检测 / 跟踪 / 瞄准 / 串口拆成独立线程与 Port；`Command` / 姿态 / 模式下沉到 `types/`，算法头不再 include `io` 或全向感知。

## 依赖方向（只允许向下）

```
apps → modules → (tasks/auto_aim + io) → types
```

- `tasks/auto_aim` 不链 `io`，也不 include `omniperception`
- 全向感知只把装甲板列表喂给 Tracker **选板**；Kalman 只吃选板结果
- Aim Module（`Timer` ~2ms）替代 `CommandGener`，不再持有 `CBoard&`

## 目录

```
types/          纯数据：Command Mode Pose ImageFrame
tools/          原工具
io/             原相机 / 电控；command.hpp using types::Command
tasks/auto_aim  原算法（YOLO / EKF / 弹道）
modules/        TacT Device / Module 薄包装
apps/           只装配：standard mt_standard sentry ...
configs/        YAML
tests/pipeline  Port 契约（Mac 上用 stub Device）
tests/legacy    原回归（Linux + OpenVINO）
library/TacT    git submodule
library/OmniScope
```

## 兵种装配

| 入口 | 组成 |
|------|------|
| `standard` | Camera + CBoard + Detector + Tracker + Aim + Uart |
| `mt_standard` | 同上 + Image Fanout + Buff + Cmd Selector |
| `sentry` | 再加 USB Camera + OmniDet（候选板进 Tracker 选板） |
| `auto_buff_debug` | 打符链 |
| `standard_mpc` / `uav` / `waggle` | 同一套 Module，MPC 打开 Planner |

macOS：`AUTO_AIM_WITH_IO=OFF`，Camera/CBoard 用 stub，Port 契约与 Linux 相同。

## 依赖

- CMake 3.16+、C++17
- yaml-cpp、Eigen3
- OpenCV（车上 4；本机 Homebrew 5 亦可，需 `OpenCV_DIR=.../opencv5`）
- 可选：fmt → OmniScope；OpenVINO / TensorRT → YOLO；Ceres → 打符

```bash
# macOS
brew install cmake yaml-cpp eigen opencv fmt nlohmann-json
```

## 构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/standard --info
```

`./build/standard` 默认 `spin_once` 8 拍后退出。`--spin` 开设备线程与框架线程。

车上 Linux：

```bash
cmake -S . -B build -DAUTO_AIM_WITH_IO=ON
```

结构图写到 `build/struct/<app>.{json,png,pdf}`。关掉：`-DAUTO_AIM_VIEW_STRUCT=OFF`。
