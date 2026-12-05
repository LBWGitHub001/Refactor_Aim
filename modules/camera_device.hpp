#ifndef MODULES_CAMERA_DEVICE_HPP
#define MODULES_CAMERA_DEVICE_HPP

#ifdef AUTO_AIM_WITH_IO
#include "modules/devices/camera_device.hpp"
namespace modules
{
template <typename App, typename OutTopic = CamToDet>
using CameraDevice = devices::CameraDevice<App, OutTopic>;
}
#else
#include "modules/stub/camera_device.hpp"
namespace modules
{
template <typename App, typename OutTopic = CamToDet>
using CameraDevice = stub::CameraDevice<App, OutTopic>;
}
#endif

#endif  // MODULES_CAMERA_DEVICE_HPP
