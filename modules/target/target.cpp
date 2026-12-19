#pragma once

// 模板实现随模块声明一起实例化。
#include "target.h"

namespace modules
{
template <typename App>
void TargetModule<App>::run()
{
  if (const auto * frame = this->Port::template get<DetToTarget>()) {
    this->Port::template send<TargetToTrack>(select.apply(*frame));
  }
}
}  // namespace modules
