#pragma once

// 模板实现随模块声明一起实例化。
#include "armor_detector.h"
#include "tact/core/data/timestamp.hpp"

namespace modules
{
template <typename App>
void ArmorDetector<App>::init()
{
  CREATE_GLOBAL_BUS(image_bus_);
}

template <typename App>
void ArmorDetector<App>::run()
{
  const FrameRef * ref = this->Port::template get<CamToDet>();
  if (ref == nullptr) {
    return;
  }
  ArmorFrame out;
  out.ref = *ref;

  const auto img_handle = image_bus_.at(tact::to_ts(ref->timestamp));
  if (img_handle.has_value() && (*img_handle)->id == ref->frame_id && !(*img_handle)->img.empty()) {
    auto raw = yolo.apply((*img_handle)->img);
    out.armors = post.apply(yolo.model.get(), std::move(raw), static_cast<int>(ref->frame_id));
  }
  this->Port::template send<DetToTrack>(std::move(out));
}
}  // namespace modules
