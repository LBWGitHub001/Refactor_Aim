#pragma once

// 模板实现随模块声明一起实例化。
#include "mpc_planning.h"

namespace modules
{
template <typename App, typename Policy>
void MpcPlanning<App, Policy>::run()
{
  const auto * sample = this->Port::template get<TrackingOutput>();
  static const TrackingSample empty;
  process.apply(sample ? *sample : empty);
  if (sample && sample->target) {
    this->Port::template send<ProjectionOutput>(Eigen::Vector4d(process.planner->debug_xyza));
  }
}
}  // namespace modules
