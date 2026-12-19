#ifndef APPS_MT_AUTO_AIM_DEBUG_APPLICATION_HPP
#define APPS_MT_AUTO_AIM_DEBUG_APPLICATION_HPP

#include <string>
#include <utility>

#include "apps/application.hpp"
#include "modules/uart/uart.h"
#include "devices/camera/camera_device.hpp"
#include "apps/params_initial.hpp"
#include "modules/async_tracking/async_tracking.h"
#include "modules/async_armor_detector/async_armor_detector.h"
#include "modules/async_submission/async_submission.h"

namespace mt_auto_aim_debug
{
/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : apps::Application
{
  modules::ParamsInitial<Application, modules::Pipeline::Async> params;
  modules::CameraDevice<Application> camera{*this};
  modules::UartModule<Application> uart{*this};
  modules::async_aim::Submission<Application> submit{*this};
  modules::async_aim::ArmorDetector<Application> detector{*this};
  modules::async_aim::TrackingModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application>, modules::UartModule<Application>,
    modules::async_aim::Submission<Application>, modules::async_aim::ArmorDetector<Application>,
    modules::async_aim::TrackingModule<Application>>());

}  // namespace mt_auto_aim_debug

#endif  // APPS_MT_AUTO_AIM_DEBUG_APPLICATION_HPP
