# auto_aim

RoboMaster 机载自瞄。装配单位都是 TacT 组件：Application、Initial、Device、Module、Process。

源行为对齐 `auto_aim_debug_mpc`。算法公式不改。检测 / 跟踪 / 规划是挂在 Module 上的 Process；相机是 Device；串口是 UART Module。

## 组件

```
Application
  ParamsInitial          Initial / ParaServer，init 里读 YAML 并 publish
  CameraDevice           Device，自有采集线程，OutPort 覆盖最新帧
  UartModule             Module；serialPro 自持线程收，框架线程发
  DetectorModule         InputTrigger，同线程调 DetectProcess
  TrackerModule          InputTrigger，同线程调 Select / PnP / Kalman
  PlannerModule          Timer 10ms，同线程调 PlanProcess
```

- 检测 / 选板 / PnP / Kalman / 规划是 **Process**，挂在对应 Module 上，没有自己的端口和框架线程。
- 相机是 **Device**。框架不 `spin` 它；`main` 里 `start()` 再 `Application::spin()`。
- UART 是 **Module**：收走 serialPro `spin(true)`，发走 `InputTrigger<PlanToUart>`。
- 跟踪用 `GimbalStateMemory::at(图像时刻)` 插值姿态；规划命令走 `PlanToUart`，不 `parent()` 找兄弟。

## 依赖方向

```
apps/mpc_debug → modules → tools
```

UART 另链 `serialPro`（serialib + 协议栈）。不要 `add_subdirectory(serialPro)` 其根工程。

## 构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j --target mpc_debug standard_pipeline_test
ctest --test-dir build --output-on-failure
./build/mpc_debug configs/sentry.yaml
```

结构图：`build/struct/mpc_debug.{json,png,pdf}`。关掉：`-DAUTO_AIM_VIEW_STRUCT=OFF`。
