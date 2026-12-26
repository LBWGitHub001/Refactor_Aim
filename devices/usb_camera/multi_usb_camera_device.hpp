#ifndef DEVICES_USB_CAMERA_MULTI_USB_CAMERA_DEVICE_HPP
#define DEVICES_USB_CAMERA_MULTI_USB_CAMERA_DEVICE_HPP

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#ifdef AUTO_AIM_WITH_IO
#include "Driver/usbcamera/usbcamera.hpp"
#endif
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 四路全向 USB 相机聚合 Device（video0 / video2 / video4 / video6）。
/// 使 sentry_multithread 可使用标准 `tact::Application` 自动装配。
struct MultiUsbCameraDevice : tact::Device<Host>
{
  using Base = tact::Device<Host>;
  static constexpr std::size_t kCameraCount = 4;

  tact::ParamReader params_;

  explicit MultiUsbCameraDevice(Host & parent) : Base(parent) {}
  MultiUsbCameraDevice(const MultiUsbCameraDevice &) = delete;
  MultiUsbCameraDevice & operator=(const MultiUsbCameraDevice &) = delete;

  void init() override
  {
    this->initParam(params_);
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    const auto cfg = assemble_sentry(params_.value()).camera;
    static constexpr std::array<const char *, kCameraCount> kNames{
      "video0", "video2", "video4", "video6"};
    for (std::size_t i = 0; i < kCameraCount; ++i) {
      impls_[i] = std::make_unique<io::USBCamera>(kNames[i], cfg);
    }
#endif
  }

#ifdef AUTO_AIM_WITH_IO
  io::USBCamera * camera(std::size_t index)
  {
    return index < kCameraCount ? impls_[index].get() : nullptr;
  }

  std::vector<io::USBCamera *> cameras()
  {
    std::vector<io::USBCamera *> out;
    out.reserve(kCameraCount);
    for (const auto & cam : impls_) {
      if (cam) out.push_back(cam.get());
    }
    return out;
  }
#endif

private:
#ifdef AUTO_AIM_WITH_IO
  std::array<std::unique_ptr<io::USBCamera>, kCameraCount> impls_;
#endif
};

}  // namespace modules

#endif  // DEVICES_USB_CAMERA_MULTI_USB_CAMERA_DEVICE_HPP
