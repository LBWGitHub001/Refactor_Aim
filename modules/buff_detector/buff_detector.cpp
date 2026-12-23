#pragma once

// 模板实现随模块声明一起实例化。
#include "buff_detector.h"
#include "tact/core/data/timestamp.hpp"

namespace modules
{
template <typename App>
void BuffDetector<App>::init()
{
  CREATE_GLOBAL_BUS(image_bus_);
}

template <typename App>
void BuffDetector<App>::run()
{
  const FrameRef * ref = this->Port::template get<CamToDet>();
  if (ref == nullptr) {
    return;
  }
  const auto img_handle = image_bus_.at(tact::to_ts(ref->timestamp));
  if (!img_handle.has_value() || (*img_handle)->id != ref->frame_id) {
    return;
  }
  auto raw = yolo.apply((*img_handle)->img);
  this->Port::template send<BuffToTrack>(post.apply(**img_handle, raw));
}
}  // namespace modules
