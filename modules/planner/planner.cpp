#pragma once

// 模板实现随模块声明一起实例化。
#include <chrono>

#include "planner.h"
#include "tact/core/data/timestamp.hpp"

namespace modules
{
template <typename App, typename Policy>
void PlannerModule<App, Policy>::init()
{
  plan_viz_bus_ = this->GlobalAccess::template CreateGlobalBus<PlanVizFrame, PlanVizTopic>();
}

template <typename App, typename Policy>
void PlannerModule<App, Policy>::run()
{
  // 定时规划节拍源：仅在 Timer<10> 入口处取一次 steady_clock::now()。
  const auto plan_ts = std::chrono::steady_clock::now();
  const TrackFrame * in = this->Port::template get<TrackToPlan>();
  static const TrackFrame empty;
  PlanTick tick = plan.apply(in ? *in : empty, plan_ts);
  if (plan_viz_bus_.valid()) {
    plan_viz_bus_.put(tact::to_ts(plan_ts), std::move(tick.viz));
  }
  if (tick.command.has_value()) {
    this->Port::template send<PlanToUart>(std::move(*tick.command));
  }
}
}  // namespace modules
