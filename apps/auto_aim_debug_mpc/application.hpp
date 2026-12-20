#ifndef APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/armor_tracker/armor_tracker.h"
#include "modules/params/initial.hpp"
#include "modules/params/param_module.hpp"
#include "modules/planner/gimbal_mpc.hpp"
#include "modules/planner/planner.h"
#include "modules/tact.hpp"
#include "modules/target/target.h"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace auto_aim_debug_mpc
{
/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : tact::Application<>
{
  modules::ParamsInitial<Application> params;
  modules::ParamModule<Application> tuner{*this};
  modules::CameraDevice<Application> camera{*this};
  modules::ArmorDetector<Application> detector{*this};
  modules::TargetModule<Application> target{*this};
  modules::UartModule<Application> uart{*this};
  modules::ArmorTracker<Application, modules::gimbal_mpc::TrackingPolicy> tracker{*this};
  modules::PlannerModule<Application, modules::gimbal_mpc::TrackingPolicy> planner{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(tact::check_application<
              modules::CameraDevice<Application>, modules::UartModule<Application>,
              modules::ArmorDetector<Application>, modules::TargetModule<Application>,
              modules::ArmorTracker<Application, modules::gimbal_mpc::TrackingPolicy>,
              modules::PlannerModule<Application, modules::gimbal_mpc::TrackingPolicy>>());

}  // namespace auto_aim_debug_mpc

#endif  // APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
