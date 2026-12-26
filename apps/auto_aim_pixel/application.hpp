#ifndef APPS_AUTO_AIM_PIXEL_APPLICATION_HPP
#define APPS_AUTO_AIM_PIXEL_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/debug_viz/debug_viz.h"
#include "modules/params/parameters.hpp"
#include "modules/pixel_detector/pixel_detector.h"
#include "modules/pixel_tracker/pixel_tracker.h"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace auto_aim_pixel
{

/// 【待测试】纯 2D 像素域观测 EKF 独立装配应用。
/// 复用 CameraDevice / UartRxDevice / UartTxModule / PlannerModule / DebugVizModule，
/// 仅替换检测与跟踪模块为隔离的 PixelArmorDetector / PixelArmorTracker。
using AppBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::PixelArmorDetector, modules::PixelArmorTracker, modules::PlannerModule<>,
  modules::DebugVizModule>;

struct Application : AppBase
{
  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/auto_aim_pixel.yaml")
  : AppBase(tact::componentArgs<modules::Parameters>(std::move(path)))
  {
  }
};

}  // namespace auto_aim_pixel

#endif  // APPS_AUTO_AIM_PIXEL_APPLICATION_HPP
