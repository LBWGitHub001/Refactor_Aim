#ifndef APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
#define APPS_SENTRY_MULTITHREAD_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/armor_detector/armor_detector.h"
#include "modules/params/initial.hpp"
#include "modules/params/param_module.hpp"
#include "modules/sentry/sentry.h"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace sentry_multithread
{
/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : tact::Application<>
{
  modules::ParamsInitial<Application> params;
  modules::ParamModule<Application> tuner{*this};
  modules::CameraDevice<Application> camera{*this};
  modules::UartModule<Application> uart{*this};
  modules::ArmorDetector<Application> detector{*this};
  modules::perception::SentryModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::UartModule<Application>,
    modules::ArmorDetector<Application>, modules::perception::SentryModule<Application>>());

}  // namespace sentry_multithread

#endif  // APPS_SENTRY_MULTITHREAD_APPLICATION_HPP
