#pragma once

// 由 sentry.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules::perception
{
void SentryModule::init()
{
#ifdef AUTO_AIM_WITH_IO
  process.usbcam1 = usbcam1_.camera();
  process.usbcam2 = usbcam2_.camera();
  process.usbcam3 = usbcam3_.camera();
  process.usbcam4 = usbcam4_.camera();
  process.ros2 = navigation_.navigation();
#endif
}

void SentryModule::run()
{
  if (const auto * frame = this->template get<"ArmorObservations">()) process.apply(*frame);
}
}  // namespace modules::perception
