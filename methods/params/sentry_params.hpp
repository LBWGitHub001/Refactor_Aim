#ifndef METHODS_PARAMS_SENTRY_PARAMS_HPP
#define METHODS_PARAMS_SENTRY_PARAMS_HPP

#include "Driver/usbcamera/usbcamera.hpp"
#include "methods/armor.hpp"

namespace modules
{

/// 哨兵全向相机的采集和标定参数，禁止用其他机器人标定值补缺。
struct SentryParams
{
  io::USBCameraParams camera;
  double fov_h{}, fov_v{}, new_fov_h{}, new_fov_v{}, mode{};
  auto_aim::Color enemy{};
};

}  // namespace modules

#endif  // METHODS_PARAMS_SENTRY_PARAMS_HPP
