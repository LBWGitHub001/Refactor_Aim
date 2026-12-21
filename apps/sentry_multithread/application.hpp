#ifndef APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
#define APPS_SENTRY_MULTITHREAD_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "devices/navigation/navigation_device.hpp"
#include "devices/usb_camera/usb_camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/params/parameters.hpp"
#include "modules/sentry/sentry.h"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace sentry_multithread
{

using AppBase = tact::ManualApplication<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::ArmorDetector, modules::UsbCameraDevice, modules::UsbCameraDevice,
  modules::UsbCameraDevice, modules::UsbCameraDevice, modules::NavigationDevice,
  modules::perception::SentryModule>;

/// 四路 USB 相机同类型，自动装配无法列多次，因此用手写成员的 ManualApplication。
struct Application : AppBase
{
  modules::Parameters params;
  modules::CameraDevice camera{*this};
  modules::UartRxDevice uart_rx{*this};
  modules::UartTxModule uart_tx{*this, uart_rx};
  modules::ArmorDetector detector{*this};
  modules::UsbCameraDevice usbcam1{*this, "video0"};
  modules::UsbCameraDevice usbcam2{*this, "video2"};
  modules::UsbCameraDevice usbcam3{*this, "video4"};
  modules::UsbCameraDevice usbcam4{*this, "video6"};
  modules::NavigationDevice navigation{*this};
  modules::perception::SentryModule sentry{*this,   usbcam1, usbcam2,
                                           usbcam3, usbcam4, navigation};

  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

}  // namespace sentry_multithread

#endif  // APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
