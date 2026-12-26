# auto_aim

RoboMaster 机载自瞄。工程按 Methods / Modules / Application 三层组织：Methods 只写算法，接口不受 TacT 约束；Modules 把算法接到 TacT 并做格式兼容；Application 只串联 Modules、Device 和 Initial。

装配单位仍是 TacT 2.0 组件：Application、Initial、Device、Module、Process。所有组件的父类型是共同宿主 `tact::Application<>`（`modules::Host`）。源行为对齐 `auto_aim`。算法公式不改。检测 / 选板 / 跟踪 / 规划是挂在 Module 上的 Process；相机是 Device；串口收是 Device，串口发是 Module，底层共用同一个 `io::UartPort`。

## auto_aim 组件

```
Application
  Parameters             Module / Parameter，启动时把 YAML 展平为 ParamTable，运行期改已有键
  CameraDevice           Device，自有采集线程，OutPort 覆盖最新帧
  UartRxDevice           Device，持有唯一 `io::UartPort`，自持读线程只写 GSM
  UartTxModule           Module；`Listen<"AimCommand">`，Depends 取同一份口写出
  ArmorDetector          Listen RawImage，同线程调 ArmorYOLOProcess / ArmorPostProcess
  ArmorTracker           Listen ArmorObservations，同线程调 SelectProcess / ArmorTrackingProcess
  PlannerModule          Timer 10ms，同线程调 PlanProcess
```

- 检测 / 选板 / 跟踪 / 规划是 **Process**，挂在对应 Module 上，没有自己的端口和框架线程。
- 相机是 **Device**。运行目标由设备在 `init()` 中启动采集线程，框架只调度 Module。
- 串口收是 **Device**：构造时创建这一份 `io::UartPort`，`init()` 打开并注册收回调，只写云台、底盘和裁判 GSM。
- 串口发是 **Module**：声明 `Depends<UartRxDevice>`，`init()` 取同一份口，框架线程在 `AimCommand` 到达时调 `write_command`。打开、停机写零命令和关口只走收端。哨兵手动装配则在构造时注入收端。
- 跟踪用 `GimbalStateMemory::at(图像时刻)` 插值姿态；规划命令走 `AimCommand`，不 `parent()` 找兄弟。

## 检测模块

- `ArmorDetector` 中的 `ArmorYOLOProcess` 负责预处理和推理，`ArmorPostProcess` 按模型解码、去重并修正角点。
- `BuffDetector` 中的 `BuffYOLOProcess` 生成原始张量，`BuffPostProcess` 选择候选框、解码关键点并关联旋转中心。两类检测器都保留帧号和采集时间，未命中时发送空观测。
- `ArmorTracker` 用选板结果做跟踪，`BuffTracker` 消费 `BuffObservations` 观测帧。命令都走端口，不 `parent()` 找兄弟。

## 组件复用

应用入口装配组件后直接调用 TacT 的 `init()` 和 `spin()`。模块和过程负责计算、设备操作、绘图及 OmniScope 指标。模块在 `init()` 里 `InitBus` 绑定 GSM 句柄，用 `initParam` + `ParamReader` 读表。访问直接组件用 `app.getComponent<T>()`，不依赖应用成员名。

`auto_aim` 和 `waggle` 共用 `ArmorTracker` 和 `PlannerModule`。云台和底盘策略分别提供姿态采样、设备状态和额外观测字段。每个应用各自拥有一份状态存储。参数服务器先发布配置，组件按注册顺序初始化，整棵树初始化完成后才进入调度。

## 应用退出

`auto_aim`、`waggle`、`auto_buff` 继承 `tact::Application<组件...>`，由框架按 Depends 和端口自动构造。运行目标定义 `TACT_RUNTIME`，由 TacT 在 `spin()` 里挂 `Exiter`：构造时屏蔽 SIGINT 和 SIGTERM，独立线程 `sigwait` 后调用 `request_stop()`，离开 `spin()` 再回收监听线程并恢复掩码。结构导出不要定义该宏。

只有运行目标启用信号监听。结构图导出和普通离线测试保留组件注册，不改变进程的信号处理。哨兵关闭 ROS 2 内置信号处理，统一通过应用退出。

## 串口与相机

所有应用共用 `UartRxDevice` 与 `UartTxModule`，底层是同一份 `io::UartPort`：`open_and_spin` 起读线程，`write_command` 写 `0x81`。接收端由 serialPro 按帧 ID 分发，收端只在初始化时绑定 TacT 全局共享内存（GSM），运行时跟踪和规划通过只读句柄取样。

| 帧 ID | 数据 | 传递方式 |
| --- | --- | --- |
| `0x14` | 云台姿态和模式 | `GimbalPose`，支持按图像时间插值 |
| `0x86`、`0x87` | 旧版、新版底盘加速度 | `ChassisState`，两版固件择一发送 |
| `0x2F` | 裁判和操作手状态 | `RefereeState`，取最新值 |
| `0x81` | 下行云台命令 | `AimCommand` 端口，关闭前发送零命令 |

现有 13 字节云台载荷不提供弹速、弹丸计数和角速度。对应字段为零，算法沿用各自的缺省处理。原 CAN 板和旧云台串口的固件需要适配以上帧协议。

主相机使用 `Driver/hikCamera` 的海康 SDK，配置名为 `hikCamera`，兼容原有的 `hikrobot`；`CameraDevice` 位于 `devices/camera`，`ImageFrame` 位于 `modules/camera`。哨兵的四路 USB 相机是 `UsbCameraDevice`（`devices/usb_camera`），ROS 导航是 `NavigationDevice`（`devices/navigation`）；`SentryProcess` 只拿指针拉流、订阅敌情并发布目标。

## 依赖方向

```
apps → {modules, devices} → {contracts, methods, Driver / tools}
```

UART 通过独立的 `serial_bus` 库收发消息。其 Git 子模块 `Driver/serial_bus/serialPro` 提供协议栈及 serialib。首次构建前运行 `git submodule update --init --recursive Driver/serial_bus/serialPro`。

## 构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
./build/apps/auto_aim configs/sentry.yaml
```

## 多应用装配

每个应用在自己的 `application.hpp` 中定义 `Application`。配置路径用 `tact::config_path`，经 `componentArgs<Parameters>` 交给参数服务器。`Parameters` 包装 TacT `Parameter`：启动时读一次 YAML，展平成字符串键值表 `tact::ParamTable` 并写入 `ParamTopic`。运行期不监视、不重载文件；`Parameters::run` 消费 OmniScope `poll_json`（`{"param":"...","value":...}`）并调用 `Parameter::set`，且不能增删键。端口写成 `InPort<T, "Name">` / `OutPort<T, "Name">`，门铃用 `Listen<"Name">`，收发用 `get<"Name">()` / `send<"Name">()`。模块用 `ParamReader` 按名字取值后组装成现有的 `DetectParams` / `TrackParams` / `PlannerParams` 等结构体。`com_port`、模型路径这类键只在 `init()` 读一次。运行目标启用外设和日志，StructView 导出和离线测试不连接硬件。

| 应用 | 主要组件 |
| --- | --- |
| `auto_aim` | 共享检测、MPC 跟踪和规划模块，使用云台姿态 |
| `waggle` | 复用上述模块，通过串口总线读取底盘和裁判系统数据 |
| `auto_buff` | BuffDetector 经 BuffObservations 交给 BuffTracker，启动时须指定 YAML |

启用硬件、推理和 OmniScope 后，运行入口位于 `build/apps/`，默认配置为 `configs/sentry_src.yaml`（能量机关入口除外）。

## StructView

默认构建会统一导出各应用的结构。也可以单独执行以下命令。

```bash
cmake --build build --target auto_aim_struct_view -j 4
```

每个应用在 `build/struct/` 下生成同名 JSON、PNG 和 PDF。导出程序在 `init()` 之后 dump，以便端口、总线和参数表都已接线。未安装 Graphviz 时生成 JSON 和 DOT。设置 `-DAUTO_AIM_VIEW_STRUCT=OFF` 可关闭导出。

## 模块目录

`modules` 承接 TacT 组合、Topic、端口载荷和 GSM。每个 TacT Module 仍用与目录同名的 `.h` / `.cpp` 声明端口、触发器和 Process；Process 位于模块内的独立子目录。载荷类型（`ImageFrame`、`ArmorFrame` 等）和插值 Memory 也放在 `modules`。组件挂在共同 `Host` 上；带策略参数的跟踪 / 规划仍是模板，头文件直接包含实现。

`methods` 只放算法及其参数、数据结构，前后接口保持算法自身形式，不出现 `tact::`、`InitBus`、Topic 或 Port。`devices` 存放设备适配，`third_party` 存放外部算法库。Application 只装配下一层组件，不直接调用 Methods。

## 驱动与组件边界

- Driver 只提供硬件接口、协议、参数结构和设备所需的线程或回调。驱动独立于 TacT，调用方可以直接使用普通 C++ 接口。
- 参数服务器负责把项目配置展平为键值表。设备和串口组件负责 TacT 生命周期、端口和 GSM 接线。
- modules 内的 Module 通过 TacT 触发器调度，Process 由所属 Module 注册和调用，并把 Methods 的自由接口转成 Topic 载荷。独立算法放在 methods，不得依赖 TacT 或 modules。

## auto_aim_pixel【待测试】

基于纯 2D 像素域灯条端点观测 EKF 的隔离式自瞄实现，与既有 `auto_aim` / `waggle` / `auto_buff` 完全解耦（不链接进 `auto_aim::modules`，仅通过 `TrackState::from_kinematic_state` 导出只读快照以复用下游规划与可视化模块）。

### 隔离目录结构

- 算法层：`methods/pixel_auto_aim/`（零 `tact::` / `modules/` 依赖）
  - `types.hpp`：物理常量、观测结构与配置参数
  - `camera_model.hpp` / `.cpp`：3 跳外参链、批量去畸变、针孔投影解析雅可比与单次 IPPE PnP 初始化
  - `frontend.hpp` / `.cpp`：边缘裁切剔除、可选绿灯误检滤除与去畸变预处理
  - `robot_model.hpp` / `.cpp`：11 维纯像素域观测 EKF（连续时间 $Q(\Delta t)$、NIS 卡方门控、Huber 缩放、Joseph form 更新）
  - `multi_tracker.hpp` / `.cpp`：多目标管理器与目标锁定/选择策略
- 模块层：
  - `modules/pixel_auto_aim/`：独立 Topic `PixelArmorObservations` / 载荷 `PixelArmorFrame` 与 `assemble_pixel_auto_aim`
  - `modules/pixel_detector/`：`PixelArmorDetector`（YOLO + Post + `PixelFrontendProcess`，无逐帧 PnP）
  - `modules/pixel_tracker/`：`PixelArmorTracker`（`PixelFilterProcess` + `PixelTrackingProcess`，输出标准 `TrackFrame` 并写入 `TrackViz` GSM）
- 应用与配置：
  - `apps/auto_aim_pixel/`：`auto_aim_pixel::Application` 与入口
  - `configs/auto_aim_pixel.yaml`：独立配置文件（含 `pixel_ekf` 参数段）
  - `tests/test_pixel_auto_aim.cpp`：雅可比差分、合成小陀螺收敛、离群 NIS 门控与 TacT 装配自检

### 组件拓扑

```
CameraDevice --RawImage--> PixelArmorDetector
                              --PixelArmorObservations--> PixelArmorTracker
                                                             --TrackedTarget--> PlannerModule --AimCommand--> UartTxModule
                                                             --(TrackViz GSM)--> DebugVizModule
```

### 构建与单元测试

```bash
cmake -S . -B cmake-build-pixel -DCMAKE_BUILD_TYPE=Release
cmake --build cmake-build-pixel --target auto_aim auto_aim_pixel auto_aim_pixel_dump_struct test_pixel_auto_aim -j 4
ctest --test-dir cmake-build-pixel --output-on-failure
```

### 待测试清单

- [ ] 真实 YOLO 角点噪声标定（标定 `pixel_ekf.pixel_obs_var` 与 `huber_k`）
- [ ] 离线视频 / 实车回放小陀螺场景下与既有 IMM 管线的精度与延迟对比
- [ ] 前哨站（3 板、`-15°` 俯仰）与平衡步兵（大板、2/4 板）适配验证
- [ ] 云台实机闭环打靶与绿灯误检滤除阈值标定（`enable_green_light_filter`）
