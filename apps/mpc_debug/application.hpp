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

namespace mpc_debug
{

/// MPC 调试线装配根。云台 / 底盘 Memory 是 Application 成员；构造时显式传入模块。
struct Application : tact::Application<>
{
  modules::ParamsInitial<Application> params;
  modules::GimbalStateMemory gimbal_states{1000};
  modules::ChassisStateMemory chassis_states{1000};
  modules::CameraDevice<Application> camera;
  modules::UartModule<Application> uart;
  modules::DetectorModule<Application> detector;
  modules::TrackerModule<Application> tracker;
  modules::PlannerModule<Application> planner;

  Application() : Application(std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml") {}

  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string source)
  : params(*this, std::move(source)),
    camera(*this),
    uart(*this, gimbal_states, chassis_states),
    detector(*this),
    tracker(*this, gimbal_states),
    planner(*this, gimbal_states)
  {
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::DetectorModule<Application>,
    modules::TrackerModule<Application>, modules::PlannerModule<Application>,
    modules::UartModule<Application>>(),
  "mpc_debug 端口必须 1-1");

}  // namespace mpc_debug

#endif  // APPS_MPC_DEBUG_APPLICATION_HPP
