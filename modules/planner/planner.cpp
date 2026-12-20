#pragma once

// 模板实现随模块声明一起实例化。
#include "planner.h"

namespace modules
{
template <typename App, typename Policy>
void PlannerModule<App, Policy>::run()
{
  const TrackFrame * in = this->Port::template get<TrackedTarget>();
  static const TrackFrame empty;
  PlanTick tick = plan.apply(in ? *in : empty);
  this->Port::template send<tact::Topic<"AimDebug">>(std::move(tick.debug));
  if (tick.command.has_value()) {
    this->Port::template send<AimCommand>(std::move(*tick.command));
  }
}
}  // namespace modules
