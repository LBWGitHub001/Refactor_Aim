#pragma once

// 模板实现随模块声明一起实例化。
#include "buff_tracker.h"

namespace modules
{
template <typename App>
void BuffTracker<App>::run()
{
  const BuffFrame * frame = this->Port::template get<BuffObservations>();
  if (frame == nullptr) {
    return;
  }
  auto command = process.apply(*frame);
  if (command.has_value()) {
    this->Port::template send<AimCommand>(std::move(*command));
  }
}
}  // namespace modules
