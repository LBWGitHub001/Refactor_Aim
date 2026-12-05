#ifndef MODULES_STUB_USB_CAMERA_DEVICE_HPP
#define MODULES_STUB_USB_CAMERA_DEVICE_HPP

#include "modules/stub/camera_device.hpp"

namespace modules
{
namespace stub
{

template <typename App, typename OutTopic, int Id>
struct UsbCameraDevice : CameraDevice<App, OutTopic>
{
  static constexpr int kId = Id;

  explicit UsbCameraDevice(App & parent, std::string config_path = {}, std::string = {})
  : CameraDevice<App, OutTopic>(parent, std::move(config_path))
  {}
};

}  // namespace stub
}  // namespace modules

#endif  // MODULES_STUB_USB_CAMERA_DEVICE_HPP
