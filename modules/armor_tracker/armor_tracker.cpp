#pragma once

// 模板实现随模块声明一起实例化。
#include "armor_tracker.h"

namespace modules
{
template <typename App, typename Policy>
void ArmorTracker<App, Policy>::run()
{
  const ArmorFrame * frame = this->Port::template get<SelectedArmors>();
  if (frame == nullptr) {
    return;
  }
  last_q_time = frame->image.timestamp;
  last_q = Eigen::Quaterniond::Identity();
  if (const auto pose = process.samples.at(frame->image.timestamp)) {
    last_q = pose->q;
  }
  TrackFrame out = process.apply(*frame);
#ifdef AUTO_AIM_WITH_OMNISCOPE
  if (out.target.has_value()) {
    const AimDebug * aim = this->Port::template get<tact::Topic<"AimDebug">>();
    const Eigen::Vector4d * projection = (aim != nullptr && aim->valid) ? &aim->xyza : nullptr;
    process.draw(frame->image.img, *out.target, projection);
    omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
  }
  omniscope::plot_image(frame->image.img, {{"name", "reprojection"}});
#endif
  this->Port::template send<TrackedTarget>(std::move(out));
}
}  // namespace modules
