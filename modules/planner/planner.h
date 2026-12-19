#pragma once

#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/planner/plan/process.hpp"

namespace modules
{

/// 10ms 定时读最新目标。没有新目标也会再规划一拍。
/// 命令走 `PlanToUart`，不注入云台、不在本线程写串口。
template <typename App>
struct PlannerModule
: tact::Module<
    App, tact::Timer<10>, tact::InPort<TrackFrame, TrackToPlan>,
    tact::OutPort<AimDebug, PlanToDraw>, tact::OutPort<io::GimbalCommand, PlanToUart>>
{
  using Base = tact::Module<
    App, tact::Timer<10>, tact::InPort<TrackFrame, TrackToPlan>,
    tact::OutPort<AimDebug, PlanToDraw>, tact::OutPort<io::GimbalCommand, PlanToUart>>;
  using typename Base::Port;

  PlanProcess<App> plan;

  /// @param parent 装配根
  explicit PlannerModule(App & parent) : Base(parent), plan(*this) {}

  void run() override;
};

}  // namespace modules

#include "planner.cpp"
