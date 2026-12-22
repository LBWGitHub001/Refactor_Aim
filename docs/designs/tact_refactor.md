# 自瞄系统 TacT 2.0 规范化与可重组架构重构

*   **Author:** lbw
*   **Status:** Proposed
*   **Date:** 2026-12-22

--------------------------------------------------------------------------------

## Overview

本设计文档规划对 [Refactor_Aim](file:///home/lbw/Project/RM2027/Refactor_Aim)（从 `auto_aim_` 首次迁移至 TacT 2.0 的工程）进行结构性重构。目标是在不改变底层核心算法公式的前提下，重新划定 `Methods`、`Modules`、`Devices`、`Contracts` 与 `Application` 的边界，消除当前版本中的模块碎片化、契约穿透、策略模板膨胀及跨车型装配不对称问题，使步兵、哨兵、能量机关等形态能够以清晰、可独立迁移的组件在 `Application` 层完成组合。

## The Problem

当前第一次迁移版本在规范性与可重组性上存在以下具体问题：

1. **Module 与 Process 边界不清**：`TargetModule` 仅做滤色与排序却单独成 Module，增加了多余的调度与端口跳数；而新成员在接入新步骤时缺乏“何时独立为 Module、何时收束为 Process”的客观判定标准。
2. **数据契约分散且跨层穿透**：`modules/topics.hpp` 既作聚合头又定义载荷，直接 `#include "Driver/serial_bus/protocol.hpp"`；`CameraDevice` 位于 `devices/`，其产出的 `ImageFrame` 却散落在 `modules/camera/`，导致单模块无法脱离当前目录独立迁移。
3. **策略模板与手写注入阻碍复用**：`ArmorTracker<Policy>` / `PlannerModule<Policy>` 为几十行的状态读取差异保留了模板头文件实现；`sentry_multithread` 因 4 路同类型 `UsbCameraDevice` 退化为 `ManualApplication` 并手写裸引用注入；`UartTxModule` 强依赖 `UartRxDevice` 且存在停机写零竞态与无界缓冲隐患。
4. **文档依赖链与实际 DAG 漂移**：文档声明单链 `apps → modules → methods → Driver / tools`，但 `devices/` 实际直接依赖 `Driver/` 并被 `apps/` 装配，目录对称性与命名后缀均不统一。

## Goals

*   **确立可判定的组件边界**：明确 `Driver / Device / Module / Process / Methods / Contracts` 的单一职责、目录映射与命名公约，提供可操作的 Module vs Process 判定清单。
*   **收束碎片化组件**：将无独立调度需求的步骤（如 `TargetModule` 的滤色选板）收束为所属 Module 内的 `Process`，并保留阶段耗时与过滤/失败计数观测。
*   **去模板化与契约收口**：移除 `ArmorTracker` / `Planner` 的 Policy 模板，改用带显式有效位的可选 GSM 句柄；建立独立扁平的 `contracts/` 契约层，切断 `Driver/` 协议穿透，热路径容器禁用 `std::list`。
*   **安全与增量迁移**：修复 `UartTxModule` 停机写零并发竞态与 `sent_` 无界缓冲；按 `mpc_debug` → `auto_aim_debug_mpc` / `waggle` → `auto_buff_debug_mpc` → `sentry_multithread` 顺序增量迁移，以 `auto_aim_struct_view` 拓扑连通性检查与 `ctest` 离线回放作为阶段门禁。

## Non-Goals

*   不修改底层核心算法公式（YOLO 推理、PnP、EKF 跟踪、MPC 规划公式保持与 `auto_aim_debug_mpc` 行为对齐）。
*   不强行将异构领域管线（装甲板自瞄 `Armor` 与能量机关 `Buff`）合并为同一个检测或跟踪 Module。
*   不修改 TacT 2.0 框架内核源码。
*   不在本期重构中破坏既有 `configs/*.yaml` 实机标定文件与 `ParamTable` 键名向后兼容性。

## Open Questions

*   **Question 1 (哨兵 4 路 USB 相机装配策略)**：采用聚合设备 `MultiUsbCameraDevice`（恢复 `tact::Application` 自动装配）还是将 `ManualApplication` 明确为多实例异构外设的合法边界？
*   **Question 2 (`devices/` 目录归属)**：保留顶层 `devices/` 与 `modules/` 平级（二者仅通过 `contracts/` 交互），还是按 `ProjectLayers.md` 全部收编到 `modules/devices/`？
*   **Question 3 (多管线 `AimCommand` 仲裁)**：当前是否有在同一可执行程序内动态切换自瞄/打符/巡航的需求（决定是否在本期引入 `DataSelector` + Watchdog 仲裁层）？

## Critical User Journeys (CUJs)

### CUJ 1: 跨车型应用装配（以步兵 `mpc_debug` 与摇摆底盘 `waggle` 为例）

*   **Given**: 底层 `contracts/`、通用底座（`Parameters`、`CameraDevice`、`UartRxDevice`、`UartTxModule`）及非模板 `ArmorDetector`、`ArmorTracker`、`Planner` 已就绪。
*   **When**: 开发者在 `apps/waggle/application.hpp` 中装配标准组件并接入底盘/裁判 GSM，在 `apps/mpc_debug/application.hpp` 中仅装配云台姿态 GSM。
*   **Then**: 两个应用无需实例化不同模板，均能通过 `tact::Application` 自动装配与 `auto_aim_struct_view` 拓扑检查；`Planner` / `ArmorTracker` 根据 GSM 显式有效位安全读取底盘状态或走缺省路径，离线回放 `AimCommand` 与原实现一致。

### CUJ 2: 单模块独立迁移与新算法接入

*   **Given**: 独立扁平的 `contracts/` 契约层与 `methods/` 纯算法库。
*   **When**: 开发者将 `ArmorTracker` 目录复制到另一个基于 TacT 2.0 的新工程，或向 `ArmorDetector` 内部新增一个几何后处理 `Process`。
*   **Then**: `ArmorTracker` 仅依赖 `contracts/` 与自身 `methods/`，不依赖其他 `modules/` 私有头或 `Driver/`；新增 `Process` 无需改动上层 `Application` 装配与 `Topic` 拓扑，且阶段耗时与计数可直接在调试输出中观测。

## Technical Plan (Architecture)

### 1. 真实分层 DAG 与目录职责

修正文档与实际依赖漂移，确立单向依赖 DAG：

```text
apps  ──▶  { modules, devices }  ──▶  { contracts, methods, Driver }
```

| 层级 / 组件 | 单一职责 | 依赖约束 |
| :--- | :--- | :--- |
| **Driver** | 硬件 SDK、串口协议帧编解码、设备自有线程 | 独立于 TacT，纯 C++ 接口 |
| **Methods** | 纯算法（YOLO、PnP、EKF、MPC、选板逻辑） | 禁止出现 `tact::`、Topic、Port、GSM |
| **Contracts** | 全局共享的 Topic 名称、Port 载荷与 GSM 状态定义 | 扁平头文件，禁止 `#include "Driver/..."` |
| **Device** | 硬件生命周期管理（`CameraDevice`、`UartRxDevice` 等） | 仅通过 `contracts/` 对外发布数据或写 GSM |
| **Module** | TacT 调度单元，持有端口、GSM 句柄与内部 `Process` | 禁止相互 `#include` 对方私有头 |
| **Process** | 挂在 Module 内的无独立调度计算步骤（格式转换 + 调 `Methods`） | 无独立端口和框架线程，保留阶段耗时/计数 |
| **Application** | 仅负责按车型组合 `Device` 与 `Module`，不写业务逻辑 | 优先使用 `tact::Application<...>` |

### 2. Module vs Process 判定清单与老代码功能映射

* **独立为 `Module` 的条件**（满足其一即可）：
  1. 存在独立调度频率（如 `Planner` 10ms 定时 vs `ArmorDetector` 帧驱动）；
  2. 存在跨模块扇出/汇聚需求或独立硬件写出口（如 `UartTxModule`）；
  3. 对应稳定的领域边界（如 `Armor` 与 `Buff` 管线分离）。
* **收束为 `Process` 的条件**：同一回调线程内顺序执行、无独立调度需求的计算步骤。

| 老代码组件 / 功能 | 重构后归属 | 变更说明 |
| :--- | :--- | :--- |
| `Parameters` | `Module`（通用底座） | 保持启动展平 YAML 与 OmniScope 运行期改键，固化优先初始化 |
| `CameraDevice` / `UsbCameraDevice` | `Device`（通用底座） | 产出 `contracts/image.hpp` 的 `ImageFrame` |
| `UartRxDevice` | `Device`（通用底座） | 仅写 `GimbalState` / `ChassisState` / `RefereeState` GSM |
| `UartTxModule` | `Module`（通用底座） | 解除对 `UartRxDevice` 裸引用，修复停机写零竞态与 `sent_` 无界缓冲 |
| `ArmorDetector` (`YOLOProcess` + `PostProcess`) | `Module` + 内部 `Process` | 纯视觉/几何步骤（含 PnP）收束于此，输出 `ArmorDetections` |
| `TargetModule` (`SelectProcess`) | **收束为 `ArmorTracker` 前置 `Process`** | 消除独立 Module 与多余 Topic 跳数；依赖 `RefereeState` 滤色排序 |
| `ArmorTracker<Policy>` | **非模板 `ArmorTrackerModule`** | 去掉 Policy 模板，按需读取可选 `ChassisState` / `RefereeState` GSM |
| `PlannerModule<Policy>` | **非模板 `PlannerModule`** | 去掉 Policy 模板，10ms 定时输出 `AimCommand` |
| `BuffDetector` / `BuffTracker` | 独立 `Buff` 领域 `Module` | 保持与 `Armor` 解耦，不强行合并 |
| `SentryModule` | `Sentry` 领域 `Module` | 消费 `ArmorDetections` 与导航数据，输出巡航/目标指令 |

### 3. 核心数据流与契约层 (`contracts/`)

```mermaid
flowchart LR
  Cam["CameraDevice"] -->|ImageFrame| Det["ArmorDetectorModule<br/>(YOLO -> Post/PnP)"]
  Det -->|ArmorDetections| Trk["ArmorTrackerModule<br/>(SelectProcess -> TrackProcess)"]
  Trk -->|TrackFrame| Pln["PlannerModule<br/>(10ms PlanProcess)"]
  Pln -->|AimCommand| Tx["UartTxModule"]

  Rx["UartRxDevice"] -.->|GSM: Gimbal / Chassis / Referee| Trk
  Rx -.->|GSM: Gimbal / Chassis / Referee| Pln
```

* **契约拆分**：将 `modules/topics.hpp` 拆分为 `contracts/image.hpp`、`contracts/detection.hpp`、`contracts/tracking.hpp`、`contracts/control.hpp`、`contracts/gsm_states.hpp`。
* **热路径与安全约束**：
  * `TrackFrame` 禁用 `std::list<Armor>`，改用连续容器（如 `std::vector`）；
  * `ChassisState` / `RefereeState` 等可选 GSM 必须携带显式 `valid` 标志或 `std::optional`，禁止静默补零；
  * `AimCommand` 强制包含 `timestamp`、`source_id` 与有效标志，为多管线 `DataSelector` 仲裁预留基础。

## Alternatives Considered

### Alternative A: 用 `DataFanout`/`DataSelector` + 统一超集 Topic 替代 `Policy` 模板

*   **Pros**: 彻底消除模块内的条件分支，理论上所有数据流均可在 `Application` 拓扑图中以路由连线呈现。
*   **Cons**: `gimbal_mpc` 与 `chassis_mpc` 差异仅约 50 行，引入运行期路由属于复杂度倒挂；会增加 100~300Hz 高频热路径的线程唤醒与拷贝开销，且“万能超集 Topic”容易让未接入底盘/裁判的应用静默读到补零数据。
*   **Reason for Rejection**: Rejected during Goldfish review（Zoom-Out 与 Design 评审指出其性能与排错成本过高；改用非模板具象 Module + 带显式有效位的可选 GSM 句柄更简洁安全）。

### Alternative B: 用带编译期 Tag 的 `UsbCameraDevice<0..3>` 替代 `ManualApplication`

*   **Pros**: 表面上满足 `tact::Application<Ts...>`“每种类型只能列一次”的约束，消除 `ManualApplication`。
*   **Cons**: 本质上是将刚去掉的模板膨胀重新引入 `Device` 层，且 4 路相机的物理拓扑映射依然分散在模板参数中。
*   **Reason for Rejection**: Rejected during Goldfish review（Design 评审指出其违背去模板化初衷；应优先在“聚合 `MultiUsbCameraDevice`”与“保留 `ManualApplication` 作为多实例外设合法边界”之间二选一）。

### Alternative C: 强行合并 `Armor`、`Buff` 与 `Sentry` 为同一套业务 Module

*   **Pros**: 表面上实现“所有车型共用完全相同的 Module 列表”。
*   **Cons**: 装甲板自瞄（4 角点 + 6DoF 刚体/小陀螺）与能量机关（关键点 + 定轴正弦旋转）在观测结构与运动学模型上天然异构，强行合并只会导致内部充满 `if (is_buff)` 胶水代码。
*   **Reason for Rejection**: Rejected during Goldfish review（Zoom-Out 与 Design 评审指出应共享通用底座 + 按需挂载独立领域管线）。

## Detailed Implementation

按“契约先行 → 单管线基准 → 多状态扩展 → 异构管线”四阶段增量推进，每阶段均须通过 `cmake --build build --target auto_aim_struct_view`（无悬空端口）与 `ctest --test-dir build --output-on-failure`（离线回放与停机写零断言）。

### 阶段 1：建立 `contracts/` 契约层与底座加固
1. **新建 `contracts/` 扁平契约头文件**（替代 `modules/topics.hpp` 及分散在 `modules/*/frame.hpp`、`modules/uart/topics.hpp` 的定义）：
   * `contracts/image.hpp`：定义 `ImageFrame`（`frame_id`、`timestamp`、`camera_id`、图像视图）。
   * `contracts/detection.hpp`：定义 `ArmorDetections`、`BuffDetections`（含 `frame_id`、`timestamp`）。
   * `contracts/tracking.hpp`：定义 `TrackFrame`（将 `std::list<Armor>` 替换为 `std::vector<Armor>`）与 `AimDebug`。
   * `contracts/control.hpp`：定义 `AimCommand`（强制包含 `timestamp`、`source_id`、`valid` 标志）。
   * `contracts/gsm_states.hpp`：定义 `GimbalState`、`ChassisState`、`RefereeState`，均附带显式 `valid` 标志，禁止 `#include "Driver/serial_bus/protocol.hpp"`。
2. **加固串口收发底座**：
   * `modules/uart/uart.h` & `modules/uart/uart.cpp`：解除头文件内联 `.cpp` 的 ODR 隐患；解除 `UartTxModule` 对 `UartRxDevice` 的裸引用强依赖，改为通过独立串口句柄或原子状态机管理 `io::UartPort` 写入与停机写零；将 `sent_` 调试缓冲改为有界环形缓冲或仅在诊断宏下启用。
   * `devices/uart/uart_rx_device.hpp`：仅写 `contracts/gsm_states.hpp` 中的 GSM 状态。
3. **清理 `modules/tact.hpp`**：按需开放 `DataSelector` 等路由组件头，保留 `Host = tact::Application<>`。

### 阶段 2：收束 `TargetModule` 与去模板化（基准应用 `mpc_debug`）
1. **合并 `TargetModule`**：
   * `modules/target/select/process.hpp`：迁入 `modules/armor_tracker/processes/select_process.hpp`，在模块内暴露滤色丢弃数与耗时统计。
   * `modules/target/target.h` & `modules/target/target.cpp`：标记废弃并在阶段 3 完成后删除。
2. **去模板化 `ArmorTracker` 与 `Planner`**：
   * `modules/armor_tracker/armor_tracker.h` & `.cpp`：移除 `<Policy>` 模板，转为独立编译单元；内部串联 `SelectProcess` → `TrackProcess`，按需读取可选 `ChassisState` / `RefereeState` GSM 句柄。
   * `modules/planner/planner.h` & `.cpp`：移除 `<Policy>` 模板，转为独立编译单元；保留 10ms 定时 `PlanProcess`，输出带时间戳的 `AimCommand`。
   * `modules/planner/gimbal_mpc.hpp` & `modules/planner/chassis_mpc.hpp`：策略逻辑内聚到模块可选配置/GSM 判空分支后删除。
3. **迁移基准应用**：
   * `apps/mpc_debug/application.hpp`：移除 `TargetModule` 与策略模板别名，使用非模板 `ArmorTrackerModule` / `PlannerModule`。

### 阶段 3：扩展 `auto_aim_debug_mpc` 与 `waggle`
1. `apps/auto_aim_debug_mpc/application.hpp`：切换至非模板 `ArmorTrackerModule` / `PlannerModule`，验证纯云台模式下的离线回放对齐。
2. `apps/waggle/application.hpp`：接入 `ChassisState` / `RefereeState` GSM，验证显式有效位读取与缺省路径无漂移。
3. `modules/CMakeLists.txt` & `apps/CMakeLists.txt`：更新编译单元列表，移除已废弃的 `modules/target/` 与旧策略头文件引用。

### 阶段 4：收尾 `auto_buff_debug_mpc`、`sentry_multithread` 与文档同步
1. `apps/auto_buff_debug_mpc/application.hpp`：切换至 `contracts/detection.hpp` 与 `contracts/control.hpp`，保持 `BuffDetector` / `BuffTracker` 独立管线。
2. `apps/sentry_multithread/application.hpp` & `devices/usb_camera/`：根据 Open Question 1 的最终拍板，落地 `MultiUsbCameraDevice` 聚合设备或保留 `ManualApplication` 边界，并确保无 ROS 2 环境下 `auto_aim_struct_view` 正常导出。
3. `README.md` & `tests/`：更新真实分层 DAG 说明（`apps → {modules, devices} → {contracts, methods, Driver}`），补充 `contracts/` 契约测试与 `build/struct/*.json` 连通性检查脚本。
