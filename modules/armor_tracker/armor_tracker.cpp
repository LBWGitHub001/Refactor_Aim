#pragma once

// 由 armor_tracker.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
template <typename Policy>
void ArmorTracker<Policy>::run()
{
  const ArmorFrame * frame = this->template get<"SelectedArmors">();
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
    const AimDebug * aim = this->template get<"AimDebug">();
    const Eigen::Vector4d * projection = (aim != nullptr && aim->valid) ? &aim->xyza : nullptr;
    process.draw(frame->image.img, *out.target, projection);
    omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
  }
  omniscope::plot_image(frame->image.img, {{"name", "reprojection"}});
#endif
  this->template send<"TrackedTarget">(std::move(out));
}
}  // namespace modules
