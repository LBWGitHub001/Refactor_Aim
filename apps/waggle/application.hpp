#ifndef APPS_WAGGLE_APPLICATION_HPP
#define APPS_WAGGLE_APPLICATION_HPP

#include <string>
#include <utility>

#include "apps/application.hpp"
#include "modules/mpc_planning/mpc_planning.h"
#include "modules/mpc_tracking/mpc_tracking.h"
#include "modules/uart/uart.h"
#include "devices/camera/camera_device.hpp"
#include "apps/params_initial.hpp"
#include "modules/planner/chassis_mpc.hpp"
#include "modules/armor_detector/armor_detector.h"

#include "modules/target/target.h"

namespace waggle
{
/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : apps::Application
{
  modules::ParamsInitial<Application, modules::Pipeline::Mpc> params;
  modules::CameraDevice<Application> camera{*this};
  modules::ArmorDetector<Application> detector{*this};
  modules::TargetModule<Application> target{*this};
  modules::UartModule<Application> uart{*this};
  modules::MpcTracking<Application, modules::chassis_mpc::TrackingPolicy> tracking{*this};
  modules::MpcPlanning<Application, modules::chassis_mpc::TrackingPolicy> planning{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(tact::check_application<
              modules::CameraDevice<Application>, modules::UartModule<Application>,
              modules::ArmorDetector<Application>, modules::TargetModule<Application>,
              modules::MpcTracking<Application, modules::chassis_mpc::TrackingPolicy>,
              modules::MpcPlanning<Application, modules::chassis_mpc::TrackingPolicy>>());

}  // namespace waggle

#endif  // APPS_WAGGLE_APPLICATION_HPP
