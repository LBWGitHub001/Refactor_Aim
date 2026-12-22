#pragma once

// 由 armor_tracker.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
template <typename Policy>
void ArmorTracker<Policy>::run()
{
  const ArmorFrame * obs = this->template get<"ArmorObservations">();
  if (obs == nullptr) {
    return;
  }
  ArmorFrame selected = select.apply(*obs);
  last_q_time = selected.image.timestamp;
  last_q = Eigen::Quaterniond::Identity();
  if (const auto pose = process.samples.at(selected.image.timestamp)) {
    last_q = pose->q;
  }
  TrackFrame out = process.apply(selected);
#ifdef AUTO_AIM_WITH_OMNISCOPE
  if (out.target.has_value()) {
    const AimDebug * aim = this->template get<"AimDebug">();
    const Eigen::Vector4d * projection = (aim != nullptr && aim->valid) ? &aim->xyza : nullptr;
    process.draw(selected.image.img, *out.target, projection);
    omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
  }
  omniscope::plot_image(selected.image.img, {{"name", "reprojection"}});
#endif
  this->template send<"TrackedTarget">(std::move(out));
}
}  // namespace modules
