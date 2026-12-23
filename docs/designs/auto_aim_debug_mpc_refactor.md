# `apps/auto_aim_debug_mpc` 逐模块解耦与 TacT 架构对齐设计文档

*   **Author:** lbw
*   **Status:** Draft
*   **Date:** 2026-12-23

--------------------------------------------------------------------------------

## Overview

本设计文档针对 `/Users/lbw/Project/RM2027/refactor_auto_aim` 中的 `apps/auto_aim_debug_mpc` 应用及其依赖的公共模块，制定逐模块的行为对齐与解耦重构方案。行为基线为原版工程 `/Users/lbw/Project/RM2027/auto_aim_/src/auto_aim_debug_mpc.cpp`。

本次重构在 `README.md` 约定的 `apps → modules → methods → Driver / tools` 三层架构下推进，核心解决三类问题：
1. 补齐并修正当前重构版与原版 `auto_aim_debug_mpc` 在遥测、绘图、异常退出与默认配置上的行为偏差；
2. 拆出独立的调试可视化模块 `DebugVizModule`，并将 `TargetModule` 降级为 `ArmorTracker` 内的 `SelectProcess`，使主控制流恢复严格单向有向无环图（DAG）；
3. 充分利用 TacT 框架的 GSM（`GlobalBus`）与 LSM（`LocalBus`）：将图像等下游仍需用于绘图的大数据迁入 GSM 实现零拷贝按时间戳读取，将模块内部状态机与 Process 间数据迁入 LSM 消除裸指针与 `friend` 耦合。

本设计允许同步调整被其他应用（`mpc_debug`、`waggle`、`sentry_multithread`、`auto_buff_debug_mpc`）共用的公共 Module 接口；目标构建环境为 Linux。

## The Problem

当前 `apps/auto_aim_debug_mpc` 虽然完成了基于 TacT 的初步拆分，但在功能一致性、模块边界和框架能力利用上存在四类核心问题：

1. **调试可视化侵入核心控制链路，导致双向环路与数据竞争**：
   - `ArmorDetector`、`ArmorTracker`、`PlannerModule`、`ParamsInitial` 均直接依赖 `omniscope` 并散落绘图与遥测代码。
   - `ArmorTracker` 为了把规划红框画在原图上，从 `PlannerModule` 拉回一条 `PlanToDraw` 反向端口，形成 `Tracker ↔ Planner` 环路；同时直接在共享的 `cv::Mat` 缓冲区上就地画点，存在画脏原图与数据竞争风险。
   - `ArmorTracker::run()` 与 `PlanProcess::apply()` 两处同时上报 `kalman_markers`，造成双线程重复遥测；`ArmorDetector::run()` 额外上报原版没有的 `"detect"` 图像。
2. **大图像载荷沿 Port 链透传，且轻量选板独占独立线程**：
   - `ImageFrame`（含 `cv::Mat`）经 `CamToDet` → `DetToTarget` → `TargetToTrack` 一路透传，不需要图像的 `TargetModule` 也被迫承载并搬运 `cv::Mat`。
   - `TargetModule` 仅执行轻量的 `Target::rank()` 滤色排序，却单独占用一个框架线程和一对跨线程 Port。
3. **TacT 的 LSM 未被使用，模块内部存在破坏封装的后门**：
   - `auto_aim_debug_mpc` 中 LSM（`LocalBus`）使用率为 0%。
   - `ArmorDetector` 通过 `yolo.model.get()` 裸指针耦合两个 Process；`UartModule` 通过 `friend struct SendProcess` 暴露私有锁和串口句柄，且 `gimbal_bus` 等成员仍为裸指针 `GlobalBus*` 而非 `WriteOnly` 句柄；`ArmorTracker` 将 `last_q_time`/`last_q` 暴露为 public 成员。
4. **行为基线偏移与异常退出隐患**：
   - 缺失原版相机 FPS 上报与 `yp_error` 遥测；`PlanProcess` 的 `ekf_x()` 索引需与 `TrackState` 核对；默认配置路径从 `configs/sentry.yaml` 偏移为 `configs/sentry_src.yaml`。
   - `UartModule::open_port()` 在打开串口失败时直接调用 `std::exit(1)`，绕过 TacT 的正常析构与 `Exiter` 清理流程。

## Goals

*   **行为基线对齐**：消除重复 `kalman_markers` 上报、移除或配置化多余的 `"detect"` 图像上报、补齐相机 FPS 与 `yp_error` 遥测、核对 `ekf_x()` 状态索引，并使 `UartModule` 异常退出走正常栈展开或 `request_stop()`。
*   **主控制流严格单向 DAG**：引入独立的 `DebugVizModule` 承载所有重投影绘图与 OmniScope 遥测，移除 `PlanToDraw` 反向端口；将 `omniscope::init` 从 `ParamsInitial` 剥离。
*   **数据面与控制面分离**：将 `ImageFrame` 迁入 GSM（`GlobalBus<ImageFrame, ImageFrameTopic>`），控制流 Port（`CamToDet`、`DetToTrack`）瘦身为轻量 `FrameRef`，`DebugVizModule` 画图前对 GSM 图像执行 `clone()` 避免污染原图。
*   **消除冗余线程与内部耦合**：将 `TargetModule` 降级为 `ArmorTracker` 内的 `SelectProcess`；在 `ArmorDetector`、`ArmorTracker`、`PlannerModule`、`UartModule` 中引入 `LocalBus`（LSM）承载状态机与 Process 间数据，移除裸指针传递与 `friend` 声明；收窄 `UartModule` 的 GSM 写权限为 `WriteOnly` 句柄。
*   **保持工程可验证性**：在 Linux 环境下所有受影响的应用与单测编译通过，`auto_aim_struct_view` 导出的结构图清晰反映单向 DAG 与 GSM/LSM 连线。

## Non-Goals

*   不修改 `methods/` 目录下的核心算法公式（YOLO 解码、EKF 状态方程、MPC 求解器）。
*   不要求在 macOS 本机编译通过（以 Linux 编译与测试结果为准）。
*   不在本仓库直接修改 `library/TacT` 底层框架源码（底层架构优化需求已独立归档至 `/Users/lbw/Project/RM2027/TacT/tact_improvements_from_auto_aim.md`）。
*   不更改串口底层帧协议（`0x14`、`0x86`/`0x87`、`0x2F`、`0x81` 保持不变）。

## Open Questions

*   **Question 1（`InPort::get<TrackToPlan>()` 语义）**：在 TacT 底层显式区分 `take()`/`peek()` 之前，需确认当前 `InPort::get<TrackToPlan>()` 在 100Hz `PlannerModule` 下读取低于 100Hz 的 `ArmorTracker` 输出时是否会读到 `nullptr`；若为消费语义，需在 `PlannerModule` 的 LSM 中缓存最近一次有效 `TrackFrame` 兜底。
*   **Question 2（默认配置路径）**：`apps/auto_aim_debug_mpc` 默认路径目前为 `configs/sentry_src.yaml`，而原版为 `configs/sentry.yaml`；需在实现阶段确认是否统一改回 `configs/sentry.yaml` 或保持 `configs/sentry_src.yaml` 并在文档中注明。

## Critical User Journeys (CUJs)

### CUJ 1: 正常调试运行（`auto_aim_debug_mpc`）

*   **Given**：Linux 环境下已连接海康相机与云台串口，通过 `./build/auto_aim_debug_mpc <config.yaml>` 启动应用，OmniScope 调试端在线。
*   **When**：相机按固定帧率采集图像并写入 GSM，串口持续写入云台姿态至 `GimbalStateMemory`，控制链路按单向 DAG 执行检测、选板、跟踪、10ms 定时规划与串口下发。
*   **Then**：
    *   云台收到与原版行为一致的控制指令（`!plan.control` 时不下发，`hypot(yaw_err, pitch_err) < fire_thresh` 时置开火位）；
    *   `DebugVizModule` 从 GSM 读取原图并 `clone()` 后绘制重投影与规划瞄准框，单次上报 `kalman_markers`、相机 FPS 与 `yp_error`，无重复上报、无原图污染；
    *   接收到 `SIGINT`/`SIGTERM` 时，经 TacT `Exiter` 优雅退出，串口发送零命令，相机线程与 OmniScope 正常关闭。

### CUJ 2: 非调试/实车部署裁剪

*   **Given**：开发者需要在实车应用（如 `mpc_debug` 或 `waggle`）中关闭可视化绘图以降低 CPU 与带宽开销。
*   **When**：在对应 `Application` 装配中不挂载 `DebugVizModule`（仅保留主控制链组件）。
*   **Then**：主控制链路（`Camera → Detector → Tracker → Planner → Uart`）无需修改任何一行模块代码即可正常运行，不产生任何图像拷贝、绘图或 OmniScope 发图开销。

### CUJ 3: 串口打开失败异常退出

*   **Given**：配置文件指定的串口设备不存在或无权限。
*   **When**：启动 `auto_aim_debug_mpc`，`UartModule::init()` 尝试打开串口失败。
*   **Then**：不再直接调用 `std::exit(1)`，而是记录错误日志并触发正常异常/停止流程，确保已初始化的组件与 `omniscope::shutdown()` 按顺序完成清理。

## Technical Plan (Architecture)

### 1. 总体拓扑：控制面（Port）、数据面（GSM）与局部状态面（LSM）分离

重构后 `apps/auto_aim_debug_mpc` 的主控制链路为严格单向 DAG，消除 `Planner → PlanToDraw → Tracker` 反向环路；调试可视化旁挂在独立 `DebugVizModule` 上，实车部署时可直接裁剪。

```text
                        [ GSM: Global Shared Memory ]
  +-------------------------------------------------------------------------------+
  | ParamTableTopic | ImageFrameTopic (32帧) | GimbalStateTopic | TrackViz / PlanViz |
  | (ParamsInitial) | (CameraDevice WOnly)  | (Uart WOnly)     | (Tracker/Plan WOnly)|
  +--------+--------+-----------+-----------+--------+---------+---------+---------+
           | ReadOnly           | ReadOnly           | ReadOnly          | ReadOnly
           v                    v                    v                   v
+-------------------+  CamToDet  +-------------------+  DetToTrack  +----------------------------------+
|   CameraDevice    | ---------> |   ArmorDetector   | -----------> |          ArmorTracker            |
|  (自有采集线程)     | (FrameRef) | [ArmorYOLOProcess]| (ArmorObs)   | [SelectProcess] (原TargetModule)  |
|  唯一图像时间戳源    |            | [ArmorPostProcess]|              | [ArmorTrackingProcess]           |
+-------------------+            +-------------------+              |  写 TrackVizTopic (GSM)          |
                                                                    +----------------+-----------------+
                                                                                     | TrackToPlan
                                                                                     | (TrackFrame)
                                                                                     v
+-------------------+ PlanToUart +-------------------+              +----------------------------------+
|    UartModule     | <--------- |   PlannerModule   |              |       DebugVizModule (独立)       |
| (serialPro收线程)  | (GimbalCmd)|  Timer<10ms>      |              |  Timer<33ms> (0 Port, 3 GSM)     |
|  唯一串口时间戳源    |            | [PlanProcess]     |              |  锚点 TrackViz -> 校验 frame_id   |
| [SendProcess]     |            |  写 PlanVizTopic  |              |  clone() 画图 + 单次上报遥测       |
+-------------------+            +-------------------+              +----------------------------------+
```

### 2. 时间戳事件源规范（硬性架构不变量）

为避免跨模块时间错位、GSM 查询未命中及画图漂移，全系统强制执行以下时间戳规范：

1. **唯一时钟域**：所有时间戳统一使用 `std::chrono::steady_clock::time_point`（单调递增时钟），严禁混用 `system_clock` 或自定义零点。
2. **仅允许在物理事件源头打戳**：
   - **图像事件源**：仅允许在 `CameraDevice` 采集返回处生成 `frame.timestamp`（优先驱动硬件时间戳，其次为采集返回时刻 `steady_clock::now()`）；
   - **串口事件源**：仅允许在 `UartModule` serialPro 接收回调处生成 `gimbal_state.timestamp` / `chassis_state.timestamp`；
   - **定时规划节拍源**：仅允许在 `PlannerModule` `Timer<10>` 入口处取一次 `plan_ts = steady_clock::now()` 用于本拍预测与 `PlanVizFrame`。
3. **下游只透传、严禁重新打戳**：`ArmorDetector`、`ArmorTracker`（含 `SelectProcess`）、`DebugVizModule` 等所有下游模块严禁调用 `steady_clock::now()` 覆盖或伪造帧时间戳，必须原样透传 `FrameRef.timestamp`。
4. **同域差值校验**：所有 TTL 超时与新鲜度判断均基于同一 `steady_clock` 域下的差值计算。

### 3. 数据面（GSM）、Port 载荷与 `DebugVizModule` 画图正确性保证

1. **图像入 GSM（`ImageFrameMemory`）**：
   - 按 TacT 标准模式继承 `tact::GlobalMemory<ImageFrame, ImageFrameTopic>` 并特化 `tact::global_memory_impl<ImageFrame, ImageFrameTopic>`（`tact::GlobalBus` 构造受保护不可直接封装）。
   - **容量推导**：按 200 FPS 相机 × 150ms 最大端到端可视化延迟估算，环形容量设为 **32 帧**（1440×1080 BGR 约 150MB）。
   - **Overrun 容错**：`ArmorDetector` 与 `DebugVizModule` 通过 `at(to_ts(ref.timestamp))` 获取 `DataHandle<ImageFrame>` 后，必须判空并校验 `img_handle->frame_id == ref.frame_id`；未命中时静默跳过并累加丢帧计数，绝不崩溃或错帧绘制。

2. **控制流 Port 载荷瘦身（精确结构体定义）**：
   - `FrameRef`（`modules/camera/frame.hpp`）：`{ uint64_t frame_id; std::chrono::steady_clock::time_point timestamp; double camera_fps; }`。
   - `ArmorObsFrame`（`modules/detector/frame.hpp`，替代原含 `cv::Mat` 的 `ArmorFrame`）：`{ FrameRef ref; std::list<auto_aim::Armor> armors; }`。
   - `CamToDet` 载荷改为 `FrameRef`；`DetToTrack`（合并原 `DetToTarget` 与 `TargetToTrack`）载荷为 `ArmorObsFrame`。

3. **独立 `DebugVizModule`（方案 B：`Timer<33>` + 0 Port + 3 GSM）与 4 条画图正确性约束**：
   - `DebugVizModule` 不声明任何 `InPort`/`OutPort`，以 `Timer<33>`（~30Hz）触发，通过 3 个 `ReadOnly` GSM 句柄（`ImageFrameTopic`、`TrackVizTopic`、`PlanVizTopic`）读取数据；非调试应用不挂载该模块即可直接通过 `tact::check_application` 1-1 端口检查。
   - `TrackVizFrame`（`TrackVizTopic`）：`{ FrameRef ref; Eigen::Matrix3d R_gimbal2world; std::vector<auto_aim::Armor> armors; std::vector<cv::Point2f> reproj_points; std::vector<tools::viz::Marker> kalman_markers; }`。
   - `PlanVizFrame`（`PlanVizTopic`）：`{ std::chrono::steady_clock::time_point timestamp; bool control; auto_aim::AimDebug aim_debug; Eigen::Vector2d yp_error; std::array<double, 8> ekf_state; }`。
   - **4 条画图正确性硬约束**：
     1. **唯一时间锚点 + `frame_id` 强校验**：先取 `TrackVizTopic` 最新快照，校验 `frame_id != last_drawn_frame_id`（去重），再按 `track_viz.ref.timestamp` 查 `ImageFrameTopic` 并强校验 `img_handle->frame_id == track_viz.ref.frame_id`；
     2. **强制 `clone()`**：拿到 GSM 原图后必须先 `cv::Mat canvas = img_handle->img.clone();`，严禁就地修改共享缓冲区；
     3. **位姿一致性**：直接使用 `TrackVizFrame` 随帧携带的 `R_gimbal2world` 做重投影，不再二次插值 `GimbalStateMemory`；
     4. **规划框新鲜度校验**：仅当 `plan_viz.control == true` 且 `|plan_viz.timestamp - track_viz.ref.timestamp| < 100ms` 时叠加规划瞄准红框。
   - **OmniScope 生命周期解耦**：新增独立 `DebugInitial` 负责 `omniscope::init(...)`，从 `ParamsInitial` 剥离，避免非调试部署（CUJ 2）裁剪 `DebugVizModule` 但保留 `ParamModule` 时触发未初始化调用。

### 3. 模块内 LSM（`LocalBus`）深化与逐 Module 改造设计

| 组件 | 改造后的职责边界 | LSM（`LocalBus`）使用方案 | 关键解耦与行为修复 |
| --- | --- | --- | --- |
| **ParamsInitial** | 仅负责启动读取 YAML 并展平发布 `ParamTable` | 无（纯 `Initial`） | 移除 `omniscope::init(...)`，将其迁至独立 `DebugInitial`（或 `DebugVizModule::init()`）。 |
| **ParamModule** | 定时轮询 OmniScope 调参 JSON 并更新 `ParamTable` | 无 | 保持纯调参职责，不再承担帧率上报。 |
| **CameraDevice** | 相机采集线程、写 GSM、发 `FrameRef` | 无 | `ImageFrame` 写入 GSM（`WriteOnly`），在 `FrameRef` 中附带 `camera_fps` 供下游遥测。 |
| **ArmorDetector** | `InputTrigger<CamToDet>`，同线程驱动 `ArmorYOLOProcess` → `ArmorPostProcess` | 新增 `LocalBus<ArmorInferState, ArmorInferTopic>` 传递推理张量与解码元参数 | 1. 消除 `yolo.model.get()` 裸指针传递，后处理通过 LSM 读取推理输出与只读模型元信息；<br>2. 移除多余的 `omniscope::plot_image(..., "detect")` 调用。 |
| **ArmorTracker** | `InputTrigger<DetToTrack>`，同线程驱动 `SelectProcess`（原 `TargetModule`）→ `ArmorTrackingProcess` | 新增 `LocalBus<TrackerLocalState, TrackerStateTopic>` 存放 `last_q_time`、`last_q`、`TrackStatus` 与丢失计数快照 | 1. 吸收 `TargetModule` 为 `SelectProcess`，减少一次线程切换；<br>2. 彻底移除重投影绘图、`omniscope::plot_image`、`omniscope::plot_markers` 及 `PlanToDraw` 端口；<br>3. 消除 public 成员 `last_q_time`/`last_q`。 |
| **PlannerModule** | `Timer<10>` 定时驱动 `PlanProcess` 计算云台控制量 | 新增 `LocalBus<PlannerLocalState, PlannerStateTopic>` 存放 `last_bullet_count`、`t0`、最近有效 `TrackFrame` 缓存与最近 `AimDebug` | 1. 移除 `PlanProcess` 中的 `omniscope::plot_markers`（交由 `DebugVizModule` 统一上报）；<br>2. 核对 `ekf_x()` 索引与 `TrackState` 维度，计算并随 `PlanToViz` 输出 `yp_error`；<br>3. 利用 LSM 缓存最近有效 `TrackFrame`，兜底 `InPort::get<TrackToPlan>()` 可能为消费语义导致的断流风险。 |
| **UartModule** | serialPro 接收线程写 GSM；`InputTrigger<PlanToUart>` 驱动 `SendProcess` 发串口 | 新增 `LocalBus<UartLocalState, UartStateTopic>` 或显式受控接口管理发送状态与离线测试记录 | 1. 移除 `friend struct SendProcess<UartModule>`；<br>2. 将 `gimbal_bus`/`chassis_bus`/`reference_bus` 收窄为 `WriteOnly` 句柄；<br>3. 移除 `open_port()` 中的 `std::exit(1)`，改为记录日志并抛出异常/调用 `request_stop()` 优雅退出。 |
| **DebugVizModule** *(新增)* | 旁挂调试模块，消费 `TrackToViz` / `PlanToViz` 与 GSM 原图 | 可选使用 LSM 缓存最新规划 `AimDebug` 供重投影叠加 | 1. 统一负责 `omniscope::init`（或配合 `DebugInitial`）、原图 `clone()` 后绘制 `"reprojection"`、单次上报 `kalman_markers`、`camera_fps` 与 `yp_error`；<br>2. 非调试应用不装配此模块即可零开销裁剪。 |

### 4. 跨应用适配策略

由于 `CameraDevice`、`ArmorDetector`、`ArmorTracker`、`PlannerModule`、`UartModule` 为多应用共享模块，本次公共接口调整将同步覆盖：
- `apps/mpc_debug`、`apps/waggle`：移除 `TargetModule` 装配，按需选择是否挂载 `DebugVizModule`；
- `apps/sentry_multithread`：同步适配 `FrameRef` + `ImageFrameTopic`（辅助 USB 相机若独立于主 `CameraDevice` 则不受影响）；
- `apps/auto_buff_debug_mpc`：若共用 `CameraDevice`，同步从 GSM 读取 `ImageFrame`；
- `tests/`：更新 `CameraDevice::inject`（同时写 GSM 与发 `FrameRef`）、移除对 `PlanToDraw` 的 mock、对齐 `UartModule` 异常退出断言。

## Alternatives Considered

### Alternative A: 继续沿 Port 链透传 `ImageFrame`（维持现状）

*   **Pros**: 无需新增 `ImageFrameTopic` GSM 缓冲，也无需改动 `CameraDevice::inject` 等离线测试桩。
*   **Cons**: 完整 `cv::Mat` 被沿 `CamToDet` → `DetToTarget` → `TargetToTrack` 多次跨线程传递；不需要图像的中间环节被迫承载大对象；多处读取同一 `cv::Mat` 缓冲区时极易因浅拷贝语义引发画脏原图或数据竞争。
*   **Reason for Rejection**: Rejected by author: 无法发挥 TacT GSM 对大数据零拷贝共享的架构优势，且无法根治下游绘图与主控制链之间的原图耦合。

### Alternative B: 保留重投影绘图在 `ArmorTracker` 内，仅对 `cv::Mat` 做 `clone()`

*   **Pros**: 改动文件数较少，无需新增 `DebugVizModule` 以及 `TrackToViz` / `PlanToViz` 端口。
*   **Cons**: 无法消除 `PlannerModule → PlanToDraw → ArmorTracker` 的反向环路；`ArmorTracker` 仍然混杂跟踪算法与调试可视化职责；实车部署无法在不改动模块代码的前提下零成本裁剪调试绘图。
*   **Reason for Rejection**: Rejected by author: 作者明确要求拆出独立的调试模块以保证主控制流严格单向 DAG 与职责纯净。

### Alternative C: 保留 `TargetModule` 为独立 Module，仅剥离 `cv::Mat`

*   **Pros**: 无需修改 `apps/` 中各应用对 `TargetModule` 的装配声明。
*   **Cons**: `TargetModule` 仅执行轻量的 `auto_aim::Target::rank()` 滤色排序，为此单独维护一个框架线程及一对跨线程 Port（`DetToTarget` / `TargetToTrack`）会带来不必要的线程唤醒与上下文切换开销。
*   **Reason for Rejection**: Rejected by author: 降级为 `ArmorTracker` 内的 `SelectProcess` 更贴合原版 `tracker.track` 逻辑，同时减少一次线程切换并简化结构图。

### Alternative D: 在本仓库直接修改 `library/TacT` 底层源码

*   **Pros**: 可以一步到位修复 `GlobalBus::latest()` 裸指针悬垂风险，并在框架层显式区分 `InPort::take()` 与 `peek()`。
*   **Cons**: 将业务应用重构与底层框架演进混在同一次变更中，增加跨仓库/子模块同步与回归验证复杂度。
*   **Reason for Rejection**: Rejected by author: 所有 TacT 底层架构改写需求统一归档至 `/Users/lbw/Project/RM2027/TacT/tact_improvements_from_auto_aim.md` 另行安排优化，本仓库仅做应用与模块层解耦。

--------------------------------------------------------------------------------

## Non-Functional Requirements

*   **Performance & Latency**:
    *   主控制链路移除 `TargetModule` 独立线程后减少 1 次跨线程队列传递；
    *   `ImageFrame` 入 GSM 后，控制流 Port 仅传递轻量 `FrameRef`（数十字节），消除大对象沿 Port 链透传；
    *   `DebugVizModule` 独立运行，不影响主控制链路（检测、跟踪、10ms 规划、串口下发）的实时性；非调试部署不挂载该模块时零开销。
*   **Thread Safety & Memory Safety**:
    *   `DebugVizModule` 绘图前必须对 GSM 返回的 `DataHandle<ImageFrame>` 中的 `cv::Mat` 执行 `clone()`，严禁就地修改共享缓冲区；
    *   在 `library/TacT` 底层改造 `GlobalBus::latest()` 之前，调用方应尽量缩短对 `latest()` 指针的使用窗口（立即值拷贝 `io::GimbalState` 局部变量后再计算），降低悬垂风险。
*   **Build & Verification Environment**:
    *   目标编译与测试环境为 Linux（不要求 macOS 本机编译通过）；`auto_aim_struct_view` 必须在 Linux 下正常导出 JSON/DOT/PNG。

--------------------------------------------------------------------------------

### Additional Resources

*   前序头脑风暴摘要：`concepts_brief.md`
*   仓库架构约定：`README.md`
*   原版行为基线：`/Users/lbw/Project/RM2027/auto_aim_/src/auto_aim_debug_mpc.cpp`
*   TacT 底层优化归档：`/Users/lbw/Project/RM2027/TacT/tact_improvements_from_auto_aim.md`

### Future Improvements

*   **TacT 底层演进落地后二次收口**：待 `RM2027/TacT` 完成 `GlobalBus::latest_handle()`、`InPort` 显式 `take()`/`peek()` 语义及 `ParamTable` 变更订阅优化后，同步升级 `library/TacT` 子模块并移除本仓库应用层的临时兜底代码（如 `PlannerModule` 对 `TrackToPlan` 的 LSM 缓存兜底）。

--------------------------------------------------------------------------------

## Detailed Implementation Plan

### Target Files to Create/Modify/Delete

#### 1. 公共 Topic、载荷与 GSM 定义

*   **`modules/camera/frame.hpp`** (Modify)
    *   **Type / Scope**: C++ Header（载荷定义）
    *   **Proposed Changes**: 新增轻量帧引用结构 `FrameRef { int frame_id; std::chrono::steady_clock::time_point timestamp; double camera_fps; }`；保留 `ImageFrame` 作为存入 GSM 的完整图像载荷。
*   **`modules/memory/image_frame_memory.hpp`** (Create)
    *   **Type / Scope**: C++ Header（GSM 存储）
    *   **Proposed Changes**: 定义 `ImageFrameMemory`（封装 `tact::GlobalBus<ImageFrame, ImageFrameTopic>`，默认环形容量 12 帧，按 `to_ts(timestamp)` 写入与读取 `DataHandle<ImageFrame>`）。
*   **`modules/topics.hpp`** (Modify)
    *   **Type / Scope**: C++ Header（Topic 注册）
    *   **Proposed Changes**: 新增 `ImageFrameTopic`（GSM）、`DetToTrack`（替代 `DetToTarget` 与 `TargetToTrack`）、`TrackToViz`、`PlanToViz`；移除 `PlanToDraw`、`DetToTarget`、`TargetToTrack`；新增 4 个模块内 LSM Topic（`ArmorInferTopic`、`TrackerStateTopic`、`PlannerStateTopic`、`UartStateTopic`）。
*   **`modules/detector/frame.hpp`** (Modify)
    *   **Type / Scope**: C++ Header（载荷定义）
    *   **Proposed Changes**: 将 `ArmorFrame`（或新增 `ArmorObsFrame`）中的 `ImageFrame image` 字段替换为 `FrameRef ref`，彻底剥离 `cv::Mat`；为 `TrackToViz` / `PlanToViz` 定义轻量调试载荷（含 `FrameRef`、跟踪状态、重投影点、`AimDebug`、`yp_error`、EKF 向量）。

#### 2. 设备与参数层解耦

*   **`devices/camera/camera_device.hpp`** (Modify)
    *   **Type / Scope**: C++ Device
    *   **Proposed Changes**: 持有 `GlobalBus<ImageFrame, ImageFrameTopic>::WriteOnly` 句柄；采集线程写入 GSM 后统计滑动窗口 `camera_fps`，仅通过 `OutPort<FrameRef, CamToDet>` 发送轻量 `FrameRef`；同步更新离线测试入口 `inject()`，使其同时写入 GSM 并发送 `FrameRef`。
*   **`modules/params/initial.hpp`** (Modify)
    *   **Type / Scope**: C++ Initial
    *   **Proposed Changes**: 移除 `omniscope::init(...)` 调用，使 `ParamsInitial` 仅负责读取 YAML 并展平发布 `tact::ParamTable`。

#### 3. 核心算法 Module 与 LSM 改造

*   **`modules/armor_detector/yolo/process.hpp`** (Modify)
    *   **Type / Scope**: C++ Process
    *   **Proposed Changes**: 从 GSM `ImageFrameTopic`（`ReadOnly`）按 `ref.timestamp` 获取 `DataHandle<ImageFrame>`；推理完成后将原始张量与只读解码元参数写入 `LocalBus<ArmorInferState, ArmorInferTopic>`，不再向外部暴露 `model` 裸指针。
*   **`modules/armor_detector/post/process.hpp`** (Modify)
    *   **Type / Scope**: C++ Process
    *   **Proposed Changes**: 从 `LocalBus<ArmorInferState, ArmorInferTopic>` 读取推理输出与解码元参数，移除 `auto_aim::YOLO*` 裸指针参数。
*   **`modules/armor_detector/armor_detector.h` & `modules/armor_detector/armor_detector.cpp`** (Modify)
    *   **Type / Scope**: C++ Module
    *   **Proposed Changes**: 输入端口改为 `InPort<FrameRef, CamToDet>`，输出端口改为 `OutPort<ArmorObsFrame, DetToTrack>`；注册 `LocalBus<ArmorInferState, ArmorInferTopic>`；移除 `omniscope::plot_image(..., "detect")` 及 `#include <omniscope/omniscope.hpp>`。
*   **`modules/target/target.h` & `modules/target/target.cpp`** (Delete)
    *   **Type / Scope**: C++ Module（废弃）
    *   **Proposed Changes**: 删除独立 `TargetModule`，其选板逻辑由 `ArmorTracker` 内的 `SelectProcess` 承接。
*   **`modules/target/select/process.hpp`** (Modify / Move to `modules/armor_tracker/select/process.hpp`)
    *   **Type / Scope**: C++ Process
    *   **Proposed Changes**: 适配为 `ArmorTracker` 内部前置 Process，对 `ArmorObsFrame.armors` 执行滤色排序，空观测帧原样透传以推进丢失计数。
*   **`modules/armor_tracker/tracking/process.hpp`** (Modify)
    *   **Type / Scope**: C++ Process
    *   **Proposed Changes**: 从 `LocalBus<TrackerLocalState, TrackerStateTopic>` 读写 `last_q_time`、`last_q` 与跟踪状态机快照；彻底移除 `draw()`、`omniscope::plot_image`、`omniscope::plot_markers` 及相关头文件依赖。
*   **`modules/armor_tracker/armor_tracker.h` & `modules/armor_tracker/armor_tracker.cpp`** (Modify)
    *   **Type / Scope**: C++ Module
    *   **Proposed Changes**: 输入端口改为 `InPort<ArmorObsFrame, DetToTrack>`，移除 `InPort<AimDebug, PlanToDraw>`；新增可选单向输出 `OutPort<TrackVizFrame, TrackToViz>`；在 `run()` 中同线程顺序调用 `SelectProcess` → `ArmorTrackingProcess`；注册 `LocalBus<TrackerLocalState, TrackerStateTopic>` 并移除 public 成员 `last_q_time`/`last_q`。
*   **`modules/planner/plan/process.hpp`** (Modify)
    *   **Type / Scope**: C++ Process
    *   **Proposed Changes**: 将 `last_bullet_count`、`t0`、最近有效 `TrackFrame` 缓存（兜底 `InPort::get<TrackToPlan>()` 可能为空的 tick）迁入 `LocalBus<PlannerLocalState, PlannerStateTopic>`；核对 `ekf_x()` 索引与 `TrackState` 实际维度，计算 `yp_error` 并填充至 `PlanVizFrame`；立即值拷贝 `samples.gimbal.latest()` 降低裸指针暴露窗口；移除 `omniscope::plot_markers` 调用。
*   **`modules/planner/planner.h` & `modules/planner/planner.cpp`** (Modify)
    *   **Type / Scope**: C++ Module
    *   **Proposed Changes**: 移除 `OutPort<AimDebug, PlanToDraw>`，新增单向 `OutPort<PlanVizFrame, PlanToViz>`；注册 `LocalBus<PlannerLocalState, PlannerStateTopic>`；移除 `#include <omniscope/omniscope.hpp>`。
*   **`modules/uart/send/process.hpp`** (Modify)
    *   **Type / Scope**: C++ Process
    *   **Proposed Changes**: 通过 `LocalBus<UartLocalState, UartStateTopic>` 与 `UartModule` 提供的显式受控发送接口交互，不再通过 `friend` 直接访问 `UartModule` 私有成员。
*   **`modules/uart/uart.h` & `modules/uart/uart.cpp`** (Modify)
    *   **Type / Scope**: C++ Module
    *   **Proposed Changes**: 移除 `friend struct SendProcess<UartModule>`；将 `gimbal_bus`/`chassis_bus`/`reference_bus` 从裸指针 `GlobalBus*` 收窄为 `WriteOnly` 句柄；移除 `open_port()` 中的 `std::exit(1)`，改为记录错误日志并抛出异常或调用 `request_stop()` 优雅退出；注册 `LocalBus<UartLocalState, UartStateTopic>`。

#### 4. 新增独立调试可视化模块

*   **`modules/debug_viz/debug_viz.h` & `modules/debug_viz/debug_viz.cpp`** (Create)
    *   **Type / Scope**: C++ Module（独立调试模块）
    *   **Proposed Changes**: 消费 `TrackToViz`、`PlanToViz` 与 GSM `ImageFrameTopic`（`ReadOnly`）；在 `init()` 中初始化 OmniScope（替代原 `ParamsInitial` 中的初始化）；通过内部 LSM 缓存最新 `PlanVizFrame`；每次收到 `TrackVizFrame` 时按时间戳从 GSM 读取原图并执行 `img.clone()`，统一绘制 `"reprojection"` 图像，单次上报 `kalman_markers`、`camera_fps` 与 `yp_error`。
*   **`modules/CMakeLists.txt`** (No Change Required)
    *   **Type / Scope**: CMake 构建配置
    *   **Proposed Changes**: `modules` 为 `INTERFACE` 库，各模板模块的 `.cpp` 由对应 `.h` 末尾 `#include` 引入，无需在 `modules/CMakeLists.txt` 中增删 `.cpp` 源文件；`DebugVizModule` 沿用 `#include "debug_viz.cpp"` 模板惯例。

#### 5. 应用装配与跨应用同步更新

*   **`apps/auto_aim_debug_mpc/application.hpp` & `apps/auto_aim_debug_mpc/main.cpp`** (Modify)
    *   **Type / Scope**: C++ Application
    *   **Proposed Changes**: 移除 `TargetModule` 成员，挂载 `DebugVizModule`；更新 `static_assert(tact::check_application<...>())`；在 `main.cpp` 顶层捕获串口等初始化异常以确保正常调用 `omniscope::shutdown()`。
*   **`apps/mpc_debug/application.hpp`、`apps/waggle/application.hpp`** (Modify)
    *   **Type / Scope**: C++ Application
    *   **Proposed Changes**: 移除 `TargetModule` 装配，按需决定是否挂载 `DebugVizModule`，更新 `check_application`。
*   **`apps/sentry_multithread/application.hpp`、`modules/sentry/sentry.h`、`modules/sentry/sentry.cpp`** (Modify)
    *   **Type / Scope**: C++ Application / Module
    *   **Proposed Changes**: 适配 `CameraDevice` 的 `FrameRef` + GSM 接口及 `ArmorDetector` 的 `DetToTrack` 输出。
*   **`apps/auto_buff_debug_mpc/application.hpp`、`modules/buff_detector/buff_detector.h`、`modules/buff_detector/buff_detector.cpp`** (Modify)
    *   **Type / Scope**: C++ Application / Module
    *   **Proposed Changes**: 若共用 `CameraDevice`，同步从 `ImageFrameTopic` GSM 读取图像帧。

#### 6. 测试与文档更新

*   **`tests/pipeline/target_tracker_test.cpp`、`tests/pipeline/detector_process_test.cpp`、`tests/pipeline/frame_pipeline_test.cpp`、`tests/pipeline/standard_pipeline_test.cpp`** (Modify)
    *   **Type / Scope**: C++ Unit / Integration Tests
    *   **Proposed Changes**: 适配 `CameraDevice::inject` 写 GSM + 发 `FrameRef`；移除对独立 `TargetModule` 与 `PlanToDraw` 的测试依赖；验证 `ArmorTracker` 内 `SelectProcess` + `ArmorTrackingProcess` 串联与 LSM 状态流转。
*   **`tests/pipeline/uart_gsm_test.cpp`** (Modify)
    *   **Type / Scope**: C++ Unit Test
    *   **Proposed Changes**: 验证 `UartModule` 使用 `WriteOnly` 句柄及打开串口失败时不再触发 `std::exit(1)`。
*   **`tests/pipeline/component_boundary_test.py`、`tests/pipeline/struct_view_test.py`** (Modify)
    *   **Type / Scope**: Python Architecture Tests
    *   **Proposed Changes**: 断言核心算法模块（`ArmorDetector`、`ArmorTracker`、`PlannerModule`、`ParamsInitial`）不包含 `omniscope` 头文件依赖；断言 `auto_aim_debug_mpc` 结构图为无环单向 DAG 且包含 `ImageFrameTopic` 与 4 个 `LocalBus` 节点。
*   **`README.md`** (Modify)
    *   **Type / Scope**: 项目文档
    *   **Proposed Changes**: 更新组件清单（移除 `TargetModule`，新增 `DebugVizModule`）以及 GSM/LSM 使用约定说明。

### Verification Plan

所有编译与测试验证均在 **Linux 环境**下执行（不要求 macOS 本机编译）：

*   **Compilation/Build**:
    *   `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4`（确认 `auto_aim_debug_mpc`、`mpc_debug`、`waggle`、`auto_buff_debug_mpc`、`sentry_multithread` 全量编译通过）。
*   **Unit & Integration Tests**:
    *   `ctest --test-dir build --output-on-failure`（覆盖 `detector_process_test`、`target_tracker_test`、`frame_pipeline_test`、`standard_pipeline_test`、`uart_gsm_test`、`param_table_test`）。
*   **Architecture & StructView Verification**:
    *   `cmake --build build --target struct_view -j 4`（或单应用目标 `auto_aim_debug_mpc_dump_struct`），运行 `component_boundary_test.py` 与 `struct_view_test.py`，核验导出的 `build/struct/auto_aim_debug_mpc.{json,png}` 无 `PlanToDraw` 反向边、无 `TargetModule` 节点，且显式展示 `ImageFrameTopic`、`TrackVizTopic`、`PlanVizTopic`。
*   **Runtime / Hardware-in-the-Loop Verification**:
    *   在 Linux 实机运行 `./build/auto_aim_debug_mpc configs/sentry.yaml`（或指定配置），在 OmniScope 中确认：仅有 `"reprojection"` 图像（无多余 `"detect"` 图像）、`kalman_markers` 单次上报、`camera_fps` 与 `yp_error` 正常显示、串口控制指令与原版一致、按下 `Ctrl+C` 优雅发送零命令退出。

--------------------------------------------------------------------------------

*Drafted with EGM*
