#pragma once

// 模板实现随模块声明一起实例化。
#include "armor_detector.h"

namespace modules
{
template <typename App>
void ArmorDetector<App>::run()
{
  const ImageFrame * frame = this->Port::template get<RawImage>();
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
  this->Port::template send<ArmorObservations>(std::move(out));
}
}  // namespace modules
