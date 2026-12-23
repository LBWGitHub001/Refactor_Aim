#ifndef APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP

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

namespace auto_aim_debug_mpc
{
/// 参数服务器与调试初始化先注册，主控制流为严格单向 DAG，DebugVizModule 旁挂读取 GSM。
struct Application : tact::Application<>
{
  modules::ParamsInitial<Application> params;
  modules::TfStaticInitial<Application> tf_static{*this};
  modules::DebugInitial<Application> debug_init{*this};
  modules::ParamModule<Application> tuner{*this};
  modules::CameraDevice<Application> camera{*this};
  modules::ArmorDetector<Application> detector{*this};
  modules::UartModule<Application> uart{*this};
  modules::ArmorTracker<Application, modules::gimbal_mpc::TrackingPolicy> tracker{*this};
  modules::PlannerModule<Application, modules::gimbal_mpc::TrackingPolicy> planner{*this};
  modules::DebugVizModule<Application> debug_viz{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(tact::check_application<
              modules::ParamsInitial<Application>, modules::TfStaticInitial<Application>,
              modules::DebugInitial<Application>, modules::ParamModule<Application>,
              modules::CameraDevice<Application>, modules::UartModule<Application>,
              modules::ArmorDetector<Application>,
              modules::ArmorTracker<Application, modules::gimbal_mpc::TrackingPolicy>,
              modules::PlannerModule<Application, modules::gimbal_mpc::TrackingPolicy>,
              modules::DebugVizModule<Application>>());

}  // namespace auto_aim_debug_mpc

#endif  // APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
