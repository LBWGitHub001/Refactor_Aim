#ifndef APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
#define APPS_SENTRY_MULTITHREAD_APPLICATION_HPP

#include "modules/omniperception/sentry_module.hpp"
#include "modules/detector/armor_detector.hpp"

namespace sentry_multithread
{
/// 组件按声明顺序注册。初始化阶段只绑定参数和端口。
struct Application : tact::Application<>
{
  const std::string config_path;
  modules::FrameInitial<Application, true> params{*this, config_path};
  modules::CameraDevice<Application> camera{*this};
  modules::UartModule<Application> uart{*this};
  modules::ArmorDetector<Application> detector{*this};
  std::unique_ptr<io::Navigation> navigation;
  modules::perception::SentryModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : config_path(tools::project_path(path))
  {
  }

  void start()
  {
    navigation = io::make_navigation();
    pipeline.start(config_path, *navigation);
    uart.start();
    camera.start();
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::UartModule<Application>,
    modules::ArmorDetector<Application>, modules::perception::SentryModule<Application>>());

}  // namespace sentry_multithread

#endif  // APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
