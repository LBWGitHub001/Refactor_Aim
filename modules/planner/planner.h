#pragma once

#include "modules/frame_pipeline.hpp"
#include "modules/planner/plan/process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// 10ms 定时读最新目标。没有新目标也会再规划一拍。
/// 命令走 `AimCommand`，画点走 `tact::Topic<"AimDebug">`，不在本线程写串口。
template <typename App, typename Policy>
struct PlannerModule : tact::Module<
                         App, tact::Timer<10>, tact::InPort<TrackFrame, TrackedTarget>,
                         tact::OutPort<AimDebug, tact::Topic<"AimDebug">>, CommandOutput>
{
  using Base = tact::Module<
    App, tact::Timer<10>, tact::InPort<TrackFrame, TrackedTarget>,
    tact::OutPort<AimDebug, tact::Topic<"AimDebug">>, CommandOutput>;
  using typename Base::Port;

  PlanProcess<App, Policy> plan;

  /// @param parent 装配根
  explicit PlannerModule(App & parent) : Base(parent), plan(*this) {}

  void run() override;
};

}  // namespace modules

#include "planner.cpp"
