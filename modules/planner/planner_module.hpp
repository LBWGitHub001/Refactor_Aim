#ifndef MODULES_PLANNER_PLANNER_MODULE_HPP
#define MODULES_PLANNER_PLANNER_MODULE_HPP

#include "io/gimbal/gimbal_link.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "plan_process.hpp"

namespace modules
{

/// 10ms 定时读最新目标。没有新目标也会再规划一拍。
template <typename App>
struct PlannerModule : tact::Module<
                         App,
                         tact::Timer<10>,
                         tact::InPort<TrackFrame, TrackToPlan>,
                         tact::OutPort<AimDebug, PlanToDraw>>
{
  using Base = tact::Module<
    App,
    tact::Timer<10>,
    tact::InPort<TrackFrame, TrackToPlan>,
    tact::OutPort<AimDebug, PlanToDraw>>;
  using typename Base::Port;

  io::GimbalLink & gimbal;
  PlanProcess<App> plan;

  /// @param parent 装配根
  /// @param link 云台下发接口，禁止通过 parent() 找兄弟模块
  explicit PlannerModule(App & parent, io::GimbalLink & link)
  : Base(parent), gimbal(link), plan(*this)
  {}

  void run() override
  {
    const TrackFrame * in = this->Port::template get<TrackToPlan>();
    std::optional<auto_aim::Target> target;
    if (in != nullptr) {
      target = in->target;
    }
    AimDebug debug = plan.apply(target, gimbal);
    this->Port::template send<PlanToDraw>(std::move(debug));
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLANNER_MODULE_HPP
