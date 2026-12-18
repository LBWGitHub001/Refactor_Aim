#ifndef MODULES_PLANNER_PLANNER_MODULE_HPP
#define MODULES_PLANNER_PLANNER_MODULE_HPP

#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "plan_process.hpp"

namespace modules
{

/// 10ms 定时读最新目标。没有新目标也会再规划一拍。
/// 命令走 `PlanToUart`，不注入云台、不在本线程写串口。
template <typename App>
struct PlannerModule : tact::Module<
                         App,
                         tact::Timer<10>,
                         tact::InPort<TrackFrame, TrackToPlan>,
                         tact::OutPort<AimDebug, PlanToDraw>,
                         tact::OutPort<io::GimbalCommand, PlanToUart>>
{
  using Base = tact::Module<
    App,
    tact::Timer<10>,
    tact::InPort<TrackFrame, TrackToPlan>,
    tact::OutPort<AimDebug, PlanToDraw>,
    tact::OutPort<io::GimbalCommand, PlanToUart>>;
  using typename Base::Port;

  PlanProcess<App> plan;

  /// @param parent 装配根
  PlannerModule(App & parent, const typename PlanProcess<App>::StateBus & gimbal)
  : Base(parent), plan(*this, gimbal) {}

  void run() override
  {
    const TrackFrame * in = this->Port::template get<TrackToPlan>();
    std::optional<auto_aim::Target> target;
    if (in != nullptr) {
      target = in->target;
    }
    PlanTick tick = plan.apply(target);
    this->Port::template send<PlanToDraw>(std::move(tick.debug));
    if (tick.command.has_value()) {
      this->Port::template send<PlanToUart>(std::move(*tick.command));
    }
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLANNER_MODULE_HPP
