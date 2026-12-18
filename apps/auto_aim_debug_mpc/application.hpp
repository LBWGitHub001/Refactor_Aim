#ifndef APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP

#include "modules/auto_aim/gimbal_mpc.hpp"
#include "modules/detector/armor_detector.hpp"

#include "modules/target/target_module.hpp"

namespace auto_aim_debug_mpc
{
/// 组件按声明顺序注册。初始化阶段只绑定参数和端口。
struct Application : tact::Application<>
{
  const std::string config_path;
  modules::FrameInitial<Application, true, true> params{*this, config_path};
  modules::CameraDevice<Application> camera{*this};
  modules::ArmorDetector<Application> detector{*this};
  modules::TargetModule<Application> target{*this};
  modules::UartModule<Application> uart{*this};
  modules::MpcTracking<Application, modules::gimbal_mpc::TrackingPolicy> tracking{*this};
  modules::MpcPlanning<Application, modules::gimbal_mpc::TrackingPolicy> planning{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : config_path(tools::project_path(path))
  {
  }

  void start()
  {
    tracking.start(config_path);
    planning.start(config_path);
    uart.start();
    camera.start();
  }
};

static_assert(tact::check_application<
              modules::CameraDevice<Application>, modules::UartModule<Application>,
              modules::ArmorDetector<Application>, modules::TargetModule<Application>,
              modules::MpcTracking<Application, modules::gimbal_mpc::TrackingPolicy>,
              modules::MpcPlanning<Application, modules::gimbal_mpc::TrackingPolicy>>());

}  // namespace auto_aim_debug_mpc

#endif  // APPS_AUTO_AIM_DEBUG_MPC_APPLICATION_HPP
