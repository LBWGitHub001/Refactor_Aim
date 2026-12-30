#ifndef APPS_SENTRY_APPLICATION_HPP
#define APPS_SENTRY_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "devices/uart/uart_rx_device.hpp"
#include "devices/usb_camera/multi_usb_camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/buff_detector/buff_detector.h"
#include "modules/buff_tracker/buff_tracker.h"
#include "modules/command_arbiter/command_arbiter.h"
#include "modules/debug_viz/debug_viz.h"
#include "modules/mode_router/mode_router.h"
#include "modules/omni_nav/omni_nav.h"
#include "modules/params/parameters.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace sentry
{

using AppBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::ModeRouterModule, modules::ArmorDetector<"ArmorImage">, modules::ArmorTracker,
  modules::PlannerModule<"ArmorCommand">, modules::BuffDetector<"BuffImage">,
  modules::BuffTracker<"BuffCommand">, modules::CommandArbiterModule,
  modules::DebugVizModule, modules::MultiUsbCameraDevice, modules::OmniNavModule>;

/// 完整哨兵应用：主云台自瞄 + 能量机关双管线，旁路独立挂载四路全向 USB 相机与 ROS2 导航转接桥。
struct Application : AppBase
{
  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/robot.template.yaml")
  : AppBase(tact::componentArgs<modules::Parameters>(std::move(path)))
  {
  }
};

}  // namespace sentry

#endif  // APPS_SENTRY_APPLICATION_HPP
