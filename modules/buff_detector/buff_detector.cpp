#pragma once

// 模板实现随模块声明一起实例化。
#include "buff_detector.h"

namespace modules
{
template <typename App>
void BuffDetector<App>::run()
{
  const ImageFrame * frame = this->Port::template get<RawImage>();
  if (frame == nullptr) {
    return;
  }
  auto raw = yolo.apply(frame->img);
  this->Port::template send<BuffObservations>(post.apply(*frame, raw));
}
}  // namespace modules
