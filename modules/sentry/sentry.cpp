#pragma once

// 模板实现随模块声明一起实例化。
#include "sentry.h"

namespace modules::perception
{
template <typename App>
void SentryModule<App>::init()
{
#ifdef AUTO_AIM_WITH_IO
  process.usbcam1 = usbcam1_.camera();
  process.usbcam2 = usbcam2_.camera();
  process.usbcam3 = usbcam3_.camera();
  process.usbcam4 = usbcam4_.camera();
  process.ros2 = navigation_.navigation();
#endif
}

template <typename App>
void SentryModule<App>::run()
{
  if (const auto * frame = this->Port::template get<ArmorObservations>()) process.apply(*frame);
}
}  // namespace modules::perception
