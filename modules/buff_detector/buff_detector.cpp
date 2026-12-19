#pragma once

// 模板实现随模块声明一起实例化。
#include "buff_detector.h"

namespace modules
{
template <typename App>
void BuffDetector<App>::run()
{
  if (const auto * frame = this->Port::template get<CamToDet>()) {
    auto raw = yolo.apply(frame->img);
    this->Port::template send<BuffToTrack>(post.apply(*frame, raw));
  }
}
}  // namespace modules
