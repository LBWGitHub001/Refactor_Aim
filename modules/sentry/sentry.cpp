#pragma once

// 模板实现随模块声明一起实例化。
#include "sentry.h"

namespace modules::perception
{
template <typename App>
void SentryModule<App>::run()
{
  if (const auto * frame = this->Port::template get<ArmorObservations>()) process.apply(*frame);
}
}  // namespace modules::perception
