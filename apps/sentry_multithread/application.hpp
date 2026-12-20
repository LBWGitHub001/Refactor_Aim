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

/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : tact::Application<>
{
  modules::Parameters<Application> params;
  modules::CameraDevice<Application> camera{*this};
  modules::UartRxDevice<Application> uart_rx{*this};
  modules::UartTxModule<Application> uart_tx{*this, uart_rx};
  modules::ArmorDetector<Application> detector{*this};
  modules::UsbCameraDevice<Application> usbcam1{*this, "video0"};
  modules::UsbCameraDevice<Application> usbcam2{*this, "video2"};
  modules::UsbCameraDevice<Application> usbcam3{*this, "video4"};
  modules::UsbCameraDevice<Application> usbcam4{*this, "video6"};
  modules::NavigationDevice<Application> navigation{*this};
  modules::perception::SentryModule<Application> sentry{*this,   usbcam1, usbcam2,
                                                        usbcam3, usbcam4, navigation};

  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::UartTxModule<Application>,
    modules::ArmorDetector<Application>, modules::perception::SentryModule<Application>>(),
  "sentry_multithread 端口必须 1-1");

}  // namespace sentry_multithread

#endif  // APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
