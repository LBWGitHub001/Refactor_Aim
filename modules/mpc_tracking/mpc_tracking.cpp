#pragma once

// 模板实现随模块声明一起实例化。
#include "mpc_tracking.h"

namespace modules
{
template <typename App, typename Policy>
void MpcTracking<App, Policy>::run()
{
  const auto * frame = this->Port::template get<TargetToTrack>();
  if (!frame) {
    return;
  }
  auto sample = process.apply(*frame);
  if (sample.target) {
    process.draw(frame->image.img, *sample.target, this->Port::template get<ProjectionOutput>());
  }
  this->Port::template send<TrackingOutput>(std::move(sample));
  omniscope::plot_image(frame->image.img, {{"name", "reprojection"}});
}
}  // namespace modules
