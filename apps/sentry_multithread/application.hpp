#ifndef APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
#define APPS_SENTRY_MULTITHREAD_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "devices/navigation/navigation_device.hpp"
#include "devices/usb_camera/multi_usb_camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/params/parameters.hpp"
#include "modules/sentry/sentry.h"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace sentry_multithread
{

using AppBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::ArmorDetector, modules::MultiUsbCameraDevice, modules::NavigationDevice,
  modules::perception::SentryModule>;

/// 哨兵多线程装配根：通过 MultiUsbCameraDevice 聚合四路 USB 相机，使用标准自动装配。
struct Application : AppBase
{
  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/sentry_src.yaml")
  : AppBase(tact::componentArgs<modules::Parameters>(std::move(path)))
  {
  }
};

}  // namespace sentry_multithread

#endif  // APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
