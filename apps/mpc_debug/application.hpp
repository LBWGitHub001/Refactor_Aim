#ifndef APPS_MPC_DEBUG_APPLICATION_HPP
#define APPS_MPC_DEBUG_APPLICATION_HPP

#include <string>
#include <utility>

#include "modules/camera/camera_module.hpp"
#include "modules/camera/gimbal_module.hpp"
#include "modules/detector/detector_module.hpp"
#include "modules/planner/planner_module.hpp"
#include "modules/tracker/tracker_module.hpp"
#include "params_initial.hpp"
#include "modules/tact.hpp"

namespace mpc_debug
{

/// MPC 调试线装配根。成员顺序保证 `init` 先填参数总线再构造消费者。
struct Application : tact::Application<>
{
  ParamsInitial<Application> params;
  modules::CameraDevice<Application> camera;
  modules::GimbalDevice<Application> gimbal;
  modules::DetectorModule<Application> detector;
  modules::TrackerModule<Application> tracker;
  modules::PlannerModule<Application> planner;

  Application()
  : Application(std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml")
  {}

  /// @param source 配置文件路径，或 YAML 文本
  /// @param from_text 为真时 `source` 是 YAML 文本
  explicit Application(std::string source, bool from_text = false)
  : params(*this, std::move(source), from_text),
    camera(*this),
    gimbal(*this),
    detector(*this),
    tracker(*this, gimbal),
    planner(*this, gimbal)
  {}
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>,
    modules::DetectorModule<Application>,
    modules::TrackerModule<Application>,
    modules::PlannerModule<Application>>(),
  "mpc_debug 端口必须 1-1");

}  // namespace mpc_debug

#endif  // APPS_MPC_DEBUG_APPLICATION_HPP
