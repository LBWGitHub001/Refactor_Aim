# auto_aim

RoboMaster 机载自瞄。装配单位都是 TacT 组件：Application、Initial、Device、Module、Process。

源行为对齐 `auto_aim_debug_mpc`。算法公式不改。检测 / 选板 / 跟踪 / 规划是挂在 Module 上的 Process；相机是 Device；串口是 UART Module。

## mpc_debug 组件

```
Application
  ParamsInitial          Initial / ParaServer，init 里读 YAML 并 publish
  CameraDevice           Device，自有采集线程，OutPort 覆盖最新帧
  UartModule             Module；serialPro 自持线程收，框架线程发
  ArmorDetector         InputTrigger，同线程调 ArmorYOLOProcess / ArmorPostProcess
  TargetModule           InputTrigger，调用 SelectProcess 滤色并排序
  TrackerModule          InputTrigger，同线程调 PnP / Kalman
  PlannerModule          Timer 10ms，同线程调 PlanProcess
```

- 检测 / 选板 / PnP / Kalman / 规划是 **Process**，挂在对应 Module 上，没有自己的端口和框架线程。
- 相机是 **Device**。框架不 `spin` 它；`main` 里 `start()` 再 `Application::spin()`。
- UART 是 **Module**：收走 serialPro `spin(true)`，发走 `InputTrigger<PlanToUart>`。
- 跟踪用 `GimbalStateMemory::at(图像时刻)` 插值姿态；规划命令走 `PlanToUart`，不 `parent()` 找兄弟。

## 检测模块

- `ArmorDetector` 中的 `ArmorYOLOProcess` 负责预处理和推理，`ArmorPostProcess` 按模型解码、去重并修正角点。异步应用先由 Submission 提交请求，检测模块等待结果并复用相同的后处理。
- `BuffDetector` 中的 `BuffYOLOProcess` 生成原始张量，`BuffPostProcess` 选择候选框、解码关键点并关联旋转中心。两类检测器都保留帧号和采集时间，未命中时发送空观测。

## 组件复用

应用选择组件、传入依赖、连接端口并管理启动和停止。模块和过程负责计算、设备操作、绘图及 OmniScope 指标。模块在初始化时通过 Topic 绑定各自的 GSM 句柄，不要求应用提供特定名称的成员。

两套 MPC 装配使用同一个 `MpcTracking` 和 `MpcPlanning`。云台和底盘策略分别提供姿态采样、设备状态和额外观测字段。每个应用各自拥有一份状态存储。先完成初始化与依赖绑定，再启动采集和调度。

## 串口与相机

所有应用共用 `UartModule`。接收端由 serialPro 按帧 ID 分发，模块只在初始化时绑定 TacT 全局共享内存（GSM），运行时通过只读句柄取样。

| 帧 ID | 数据 | 传递方式 |
| --- | --- | --- |
| `0x14` | 云台姿态和模式 | `GimbalStateTopic`，支持按图像时间插值 |
| `0x86`、`0x87` | 旧版、新版底盘加速度 | `ChassisStateTopic`，两版固件择一发送 |
| `0x2F` | 裁判和操作手状态 | `ReferenceStateTopic`，取最新值 |
| `0x81` | 下行云台命令 | `PlanToUart` 端口，关闭前发送零命令 |

现有 13 字节云台载荷不提供弹速、弹丸计数和角速度。对应字段为零，算法沿用各自的缺省处理。原 CAN 板和旧云台串口的固件需要适配以上帧协议。

主相机使用 `Driver/hikCamera` 的海康 SDK，配置名为 `hikCamera`，兼容原有的 `hikrobot`；Module 层的 `CameraDevice` 与 `ImageFrame` 位于 `modules/camera`。哨兵的辅助 USB 相机位于 `Driver/usbcamera`。

## 依赖方向

```
apps → modules → Driver → tools
```

UART 通过独立的 `serial_bus` 库收发消息。其 Git 子模块 `Driver/serial_bus/serialPro` 提供协议栈及 serialib。首次构建前运行 `git submodule update --init --recursive Driver/serial_bus/serialPro`。

## 构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
./build/mpc_debug configs/sentry.yaml
```

## 多应用装配

每个应用在自己的 `application.hpp` 中定义 `Application`。构造和 `init()` 只完成组件注册、参数发布与接线。运行入口负责启动设备和推理，退出时停止调度并释放资源。

| 应用 | 主要组件 |
| --- | --- |
| `mpc_debug` | 相机、串口、检测、跟踪和规划 |
| `auto_aim_debug_mpc` | 共享检测、MPC 跟踪和规划模块，使用云台姿态 |
| `waggle` | 复用上述模块，通过串口总线读取底盘和裁判系统数据 |
| `mt_auto_aim_debug` | 异步提交请求，ArmorDetector 等待推理并后处理，再交给跟踪模块 |
| `auto_buff_debug_mpc` | BuffDetector 经 BuffToTrack 发送观测帧，启动时须指定 YAML |
| `sentry_multithread` | 检测结果触发全向感知和决策，运行入口连接 ROS 2 |

启用硬件、推理和 OmniScope 后，新增的运行入口位于 `build/apps/`，默认配置为 `configs/sentry_src.yaml`（能量机关入口除外）。哨兵可执行程序还依赖 ROS 2、std_msgs 和 sp_msgs。缺少这些依赖时仍可导出哨兵结构图。

## StructView

默认构建会统一导出各应用的结构。也可以单独执行以下命令。

```bash
cmake --build build --target auto_aim_struct_view -j 4
```

每个应用在 `build/struct/` 下生成同名 JSON、PNG 和 PDF。未安装 Graphviz 时生成 JSON 和 DOT。设置 `-DAUTO_AIM_VIEW_STRUCT=OFF` 可关闭导出。
