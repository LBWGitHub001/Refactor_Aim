#ifndef APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP

#include <string>
#include <utility>

#include "apps/application.hpp"
#include "modules/uart/uart.h"
#include "devices/camera/camera_device.hpp"
#include "apps/params_initial.hpp"
#include "modules/buff/buff.h"

#include "modules/buff_detector/buff_detector.h"

namespace auto_buff_debug_mpc
{
/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : apps::Application
{
  modules::ParamsInitial<Application, modules::Pipeline::Buff> params;
  modules::CameraDevice<Application> camera{*this};
  modules::UartModule<Application> uart{*this};
  modules::BuffDetector<Application> detector{*this};
  modules::buff::BuffModule<Application> pipeline{*this};

  explicit Application(std::string path = "configs/sentry_src.yaml")
  : params(*this, std::move(path))
  {
  }
};

static_assert(tact::check_application<
              modules::CameraDevice<Application>, modules::UartModule<Application>,
              modules::BuffDetector<Application>, modules::buff::BuffModule<Application>>());

}  // namespace auto_buff_debug_mpc

#endif  // APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP
