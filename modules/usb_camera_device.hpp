#ifndef MODULES_USB_CAMERA_DEVICE_HPP
#define MODULES_USB_CAMERA_DEVICE_HPP

#ifdef AUTO_AIM_WITH_IO
#include "modules/devices/usb_camera_device.hpp"
namespace modules
{
template <typename App, typename OutTopic, int Id>
using UsbCameraDevice = devices::UsbCameraDevice<App, OutTopic, Id>;
}
#else
#include "modules/stub/usb_camera_device.hpp"
namespace modules
{
template <typename App, typename OutTopic, int Id>
using UsbCameraDevice = stub::UsbCameraDevice<App, OutTopic, Id>;
}
#endif

#endif  // MODULES_USB_CAMERA_DEVICE_HPP
