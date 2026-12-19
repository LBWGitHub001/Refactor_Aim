#pragma once

// 模板实现随模块声明一起实例化。
#include "planner.h"

namespace modules
{
template <typename App>
void PlannerModule<App>::run()
{
  const TrackFrame * in = this->Port::template get<TrackToPlan>();
  std::optional<auto_aim::TrackState> target;
  if (in != nullptr) {
    target = in->target;
  }
  PlanTick tick = plan.apply(target);
  this->Port::template send<PlanToDraw>(std::move(tick.debug));
  if (tick.command.has_value()) {
    this->Port::template send<PlanToUart>(std::move(*tick.command));
  }
}
}  // namespace modules
