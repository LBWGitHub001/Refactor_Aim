#ifndef APPS_MT_AUTO_AIM_DEBUG_APPLICATION_HPP
#define APPS_MT_AUTO_AIM_DEBUG_APPLICATION_HPP

#include "modules/auto_aim/multithread/async_modules.hpp"
#include "modules/detector/async_armor_detector.hpp"

namespace mt_auto_aim_debug
{
/// 组件按声明顺序注册。初始化阶段只绑定参数和端口。
struct Application : tact::Application<>
{
  const std::string config_path;
  modules::FrameInitial<Application, false, true> params{*this, config_path};
  modules::CameraDevice<Application> camera{*this};
  modules::UartModule<Application> uart{*this};
  modules::async_aim::Submission<Application> submit{*this};
  modules::async_aim::ArmorDetector<Application> detector{*this};
  modules::async_aim::TrackingModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : config_path(tools::project_path(path))
  {
  }

  void start()
  {
    detector.start(submit.start(config_path));
    pipeline.start(config_path);
    uart.start();
    camera.start();
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::UartModule<Application>,
    modules::async_aim::Submission<Application>, modules::async_aim::ArmorDetector<Application>,
    modules::async_aim::TrackingModule<Application>>());

}  // namespace mt_auto_aim_debug

#endif  // APPS_MT_AUTO_AIM_DEBUG_APPLICATION_HPP
