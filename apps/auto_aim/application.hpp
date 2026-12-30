#ifndef APPS_AUTO_AIM_APPLICATION_HPP
#define APPS_AUTO_AIM_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/debug_viz/debug_viz.h"
#include "modules/params/parameters.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace auto_aim
{

using AppBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::ArmorDetector<>, modules::ArmorTracker, modules::PlannerModule<>,
  modules::DebugVizModule>;

/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : AppBase
{
  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/robot.template.yaml")
  : AppBase(tact::componentArgs<modules::Parameters>(std::move(path)))
  {
  }
};

}  // namespace auto_aim

#endif  // APPS_AUTO_AIM_APPLICATION_HPP
