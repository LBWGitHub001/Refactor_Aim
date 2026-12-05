# auto_aim

RoboMaster 机载自瞄。装配单位都是 TacT 组件：Application、Initial、Device、Module、Process。

源行为对齐 `auto_aim_debug_mpc`。算法公式不改。检测 / 跟踪 / 规划是挂在 Module 上的 Process；相机、云台是 Device。硬件实现跟对应 Device 放在同一目录。

## 组件

```
Application
  ParamsInitial          Initial / ParaServer，init 里读 YAML 并 publish
  CameraDevice           Device，自有采集线程，OutPort 覆盖最新帧
  GimbalDevice           Device，串口线程在 SDK 里，状态进 GlobalBus
  DetectorModule         InputTrigger，同线程调 DetectProcess
  TrackerModule          InputTrigger，同线程调 TrackProcess
  PlannerModule          Timer 10ms，同线程调 PlanProcess
```

- 检测 / 跟踪 / 规划算法是 **Process**，挂在对应 Module 上，没有自己的端口和框架线程。
- 相机、云台是 **Device**。框架不 `spin` 它们；`main` 里 `start()` 再 `Application::spin()`。
- 跟踪、规划通过构造注入的 `GimbalLink` 查姿态和下发，不 `parent()` 找兄弟。

## 依赖方向

```
apps/mpc_debug → modules → types / tools
```

## 构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j --target mpc_debug standard_pipeline_test
ctest --test-dir build --output-on-failure
./build/mpc_debug configs/sentry.yaml
```

结构图：`build/struct/mpc_debug.{json,png,pdf}`。关掉：`-DAUTO_AIM_VIEW_STRUCT=OFF`。
