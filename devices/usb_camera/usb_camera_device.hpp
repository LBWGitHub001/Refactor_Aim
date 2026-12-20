#ifndef DEVICES_USB_CAMERA_USB_CAMERA_DEVICE_HPP
#define DEVICES_USB_CAMERA_USB_CAMERA_DEVICE_HPP

#include <memory>
#include <string>
#include <utility>

#ifdef AUTO_AIM_WITH_IO
#include "Driver/usbcamera/usbcamera.hpp"
#endif
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 一路 USB 相机 Device。采集线程仍在 Driver 内，无 TacT Port。
///
/// 只在运行目标按 `SentryParams` 打开。结构导出和离线测试只绑定参数表。
template <typename App>
struct UsbCameraDevice : tact::Device<App>
{
  using Base = tact::Device<App>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTopic>;

  TableBus::ReadOnly table_;

  /// @param parent 装配根
  /// @param open_name Video4Linux 设备名，如 `video0`
  explicit UsbCameraDevice(App & parent, std::string open_name)
  : Base(parent), open_name_(std::move(open_name))
  {
  }
  UsbCameraDevice(const UsbCameraDevice &) = delete;
  UsbCameraDevice & operator=(const UsbCameraDevice &) = delete;

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    impl_ = std::make_unique<io::USBCamera>(open_name_, assemble_sentry(table_.value()).camera);
#endif
  }

#ifdef AUTO_AIM_WITH_IO
  /// Process 拉流使用的同一路相机。
  io::USBCamera * camera() { return impl_.get(); }
#endif

private:
  std::string open_name_;
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<io::USBCamera> impl_;
#endif
};

}  // namespace modules

#endif  // DEVICES_USB_CAMERA_USB_CAMERA_DEVICE_HPP
