#ifndef APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
#define APPS_SENTRY_MULTITHREAD_APPLICATION_HPP

#include "modules/omniperception/sentry_module.hpp"

namespace sentry_multithread
{
/// 组件按声明顺序注册。初始化阶段只绑定参数和端口。
struct Application : tact::Application<>
{
  const std::string config_path;
  modules::FrameInitial<Application, true> params{*this, config_path};
  modules::CameraDevice<Application> camera{*this};
  modules::DriverDevice<Application, io::CBoard> link{*this};
  modules::DetectorModule<Application> detector{*this};
  std::unique_ptr<io::Navigation> navigation;
  modules::perception::SentryModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : config_path(tools::project_path(path))
  {
  }

  void start()
  {
    navigation = io::make_navigation();
    pipeline.start(config_path, link.open(config_path), *navigation);
    camera.start();
  }

  void finish() {}
};

static_assert(tact::check_application<
              modules::CameraDevice<Application>, modules::DetectorModule<Application>,
              modules::perception::SentryModule<Application>>());

}  // namespace sentry_multithread

#endif  // APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
