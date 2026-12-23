#pragma once

#include "modules/frame_pipeline.hpp"
#include "modules/planner/plan/process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// 10ms 定时读最新目标。没有新目标也会再规划一拍。
/// 命令走 `PlanToUart`，调试快照写 `PlanVizTopic`（GSM），不在本线程写串口或绘图。
template <typename App, typename Policy>
struct PlannerModule : tact::Module<
                         App, tact::Timer<10>, tact::InPort<TrackFrame, TrackToPlan>,
                         CommandOutput>
{
  using Base = tact::Module<
    App, tact::Timer<10>, tact::InPort<TrackFrame, TrackToPlan>, CommandOutput>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using PlanVizBus = tact::GlobalBus<PlanVizFrame, PlanVizTopic>;

  PlanProcess<App, Policy> plan;
  PlanVizBus::WriteOnly plan_viz_bus_;

  /// @param parent 装配根
  explicit PlannerModule(App & parent) : Base(parent), plan(*this) {}

  void init() override;
  void run() override;
};

}  // namespace modules

#include "planner.cpp"
