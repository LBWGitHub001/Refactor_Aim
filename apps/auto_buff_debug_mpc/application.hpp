#ifndef APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP
#define APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP

#include <string>
#include <utility>

#include "devices/camera/camera_device.hpp"
#include "modules/buff_detector/buff_detector.h"
#include "modules/buff_tracker/buff_tracker.h"
#include "modules/params/parameters.hpp"
#include "modules/tact.hpp"
#include "modules/uart/uart.h"
#include "tact/component/application.hpp"

namespace auto_buff_debug_mpc
{

using AppBase = tact::Application<
  modules::Parameters, modules::CameraDevice, modules::UartRxDevice, modules::UartTxModule,
  modules::BuffDetector, modules::BuffTracker>;

/// 参数服务器先注册，组件在 TacT 初始化阶段绑定参数并准备运行资源。
struct Application : AppBase
{
  /// @param path 配置文件路径，或带换行的 YAML 文本
  explicit Application(std::string path = "configs/sentry_src.yaml")
  : AppBase(tact::componentArgs<modules::Parameters>(std::move(path)))
  {
  }
};

}  // namespace auto_buff_debug_mpc

#endif  // APPS_AUTO_BUFF_DEBUG_MPC_APPLICATION_HPP
