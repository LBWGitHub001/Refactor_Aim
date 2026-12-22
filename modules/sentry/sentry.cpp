#include "modules/sentry/sentry.h"

namespace modules::perception
{
void SentryModule::init()
{
#ifdef AUTO_AIM_WITH_IO
  auto & cams = this->getComponent<MultiUsbCameraDevice>();
  auto & nav = this->getComponent<NavigationDevice>();
  process.usbcam1 = cams.camera(0);
  process.usbcam2 = cams.camera(1);
  process.usbcam3 = cams.camera(2);
  process.usbcam4 = cams.camera(3);
  process.ros2 = nav.navigation();
#endif
}

void SentryModule::run()
{
  if (const auto * frame = this->template get<"ArmorObservations">()) process.apply(*frame);
}
}  // namespace modules::perception
