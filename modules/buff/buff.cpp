#pragma once

// 模板实现随模块声明一起实例化。
#include "buff.h"

namespace modules::buff
{
template <typename App>
void BuffModule<App>::run()
{
  if (const auto * frame = this->Port::template get<BuffToTrack>()) process.apply(*frame);
}
}  // namespace modules::buff
