#ifndef APPS_MPC_DEBUG_APPLICATION_HPP
#define APPS_MPC_DEBUG_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/debug_viz/debug_viz.h"
#include "modules/debug_viz/initial.hpp"
#include "modules/params/initial.hpp"
#include "modules/params/param_module.hpp"
#include "modules/planner/gimbal_mpc.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "modules/tf/initial.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace mpc_debug
{

/// MPC 调试线装配根。状态由 TacT 应用级 GSM 按 Topic 持有。
struct Application : tact::Application<>
{
  modules::ParamsInitial<Application> params;
  modules::TfStaticInitial<Application> tf_static;
  modules::DebugInitial<Application> debug_init;
  modules::ParamModule<Application> tuner;
  modules::CameraDevice<Application> camera;
  modules::UartModule<Application> uart;
  modules::ArmorDetector<Application> detector;
  modules::ArmorTracker<Application, modules::gimbal_mpc::TrackingPolicy> tracker;
  modules::PlannerModule<Application, modules::gimbal_mpc::TrackingPolicy> planner;
  modules::DebugVizModule<Application> debug_viz;

  Application() : Application(std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml") {}

  /// @param source 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string source)
  : params(*this, std::move(source)),
    tf_static(*this),
    debug_init(*this),
    tuner(*this),
    camera(*this),
    uart(*this),
    detector(*this),
    tracker(*this),
    planner(*this),
    debug_viz(*this)
  {
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::ArmorDetector<Application>,
    modules::ArmorTracker<Application, modules::gimbal_mpc::TrackingPolicy>,
    modules::PlannerModule<Application, modules::gimbal_mpc::TrackingPolicy>,
    modules::UartModule<Application>, modules::DebugVizModule<Application>>(),
  "mpc_debug 端口必须 1-1");

}  // namespace mpc_debug

#endif  // APPS_MPC_DEBUG_APPLICATION_HPP
