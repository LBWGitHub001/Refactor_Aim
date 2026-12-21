#ifndef APPS_MPC_DEBUG_APPLICATION_HPP
#define APPS_MPC_DEBUG_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/params/parameters.hpp"
#include "modules/planner/gimbal_mpc.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "modules/target/target.h"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace mpc_debug
{

using Tracker = modules::ArmorTracker<modules::gimbal_mpc::TrackingPolicy>;
using Planner = modules::PlannerModule<modules::gimbal_mpc::TrackingPolicy>;
using AppBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::ArmorDetector, modules::TargetModule, Tracker, Planner>;

/// MPC 调试线装配根。状态由 TacT 应用级 GSM 按 Topic 持有。
struct Application : AppBase
{
  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit Application(
    std::string source = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml")
  : AppBase(tact::componentArgs<modules::Parameters>(std::move(source)))
  {
  }
};

}  // namespace mpc_debug

#endif  // APPS_MPC_DEBUG_APPLICATION_HPP
