#pragma once

// 由 armor_detector.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
void ArmorDetector::run()
{
  const ImageFrame * frame = this->template get<"RawImage">();
  if (frame == nullptr) {
    return;
  }
  auto raw = yolo.apply(frame->img);
  ArmorFrame out;
  out.image = *frame;
  out.armors = post.apply(yolo.model.get(), std::move(raw), frame->id);
#ifdef AUTO_AIM_WITH_OMNISCOPE
  if (!frame->img.empty()) {
    omniscope::plot_image(frame->img, {{"name", "detect"}});
  }
#endif
  this->template send<"ArmorObservations">(std::move(out));
}
}  // namespace modules
