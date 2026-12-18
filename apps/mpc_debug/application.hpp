#ifndef APPS_MPC_DEBUG_APPLICATION_HPP
#define APPS_MPC_DEBUG_APPLICATION_HPP

#include <string>
#include <utility>

#include "modules/camera/camera_module.hpp"
#include "modules/detector/detector_module.hpp"
#include "modules/memory/chassis_state_memory.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "modules/planner/planner_module.hpp"
#include "modules/tracker/tracker_module.hpp"
#include "modules/uart/uart_module.hpp"
#include "modules/params_initial.hpp"
#include "modules/tact.hpp"

#include "modules/target/target_module.hpp"

namespace mpc_debug
{

/// MPC 调试线装配根。状态由 TacT 应用级 GSM 按 Topic 持有。
struct Application : tact::Application<>
{
  modules::ParamsInitial<Application> params;
  modules::CameraDevice<Application> camera;
  modules::UartModule<Application> uart;
  modules::DetectorModule<Application> detector;
  modules::TargetModule<Application> target{*this};
  modules::TrackerModule<Application> tracker;
  modules::PlannerModule<Application> planner;

  Application() : Application(std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml") {}

  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string source)
  : params(*this, std::move(source)),
    camera(*this),
    uart(*this),
    detector(*this),
    tracker(*this),
    planner(*this)
  {
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::DetectorModule<Application>, modules::TargetModule<Application>,
    modules::TrackerModule<Application>, modules::PlannerModule<Application>,
    modules::UartModule<Application>>(),
  "mpc_debug 端口必须 1-1");

}  // namespace mpc_debug

#endif  // APPS_MPC_DEBUG_APPLICATION_HPP
