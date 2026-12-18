#ifndef APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP

#include "modules/auto_buff/buff_module.hpp"

#include "modules/detector/buff_detector.hpp"

namespace auto_buff_debug_mpc
{
/// 组件按声明顺序注册。初始化阶段只绑定参数和端口。
struct Application : tact::Application<>
{
  const std::string config_path;
  modules::FrameInitial<Application, false> params{*this, config_path};
  modules::CameraDevice<Application> camera{*this};
  modules::UartModule<Application> uart{*this};
  modules::BuffDetector<Application> detector{*this};
  modules::buff::BuffModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : config_path(tools::project_path(path))
  {
  }

  void start()
  {
    detector.start(config_path);
    pipeline.start(config_path);
    uart.start();
    camera.start();
  }
};

static_assert(tact::check_application<
              modules::CameraDevice<Application>, modules::UartModule<Application>,
              modules::BuffDetector<Application>, modules::buff::BuffModule<Application>>());

}  // namespace auto_buff_debug_mpc

#endif  // APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP
