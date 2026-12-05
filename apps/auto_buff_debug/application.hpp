#ifndef APPS_AUTO_BUFF_DEBUG_APPLICATION_HPP
#define APPS_AUTO_BUFF_DEBUG_APPLICATION_HPP

#include <string>
#include <utility>

#include "modules/buff/buff_detector_module.hpp"
#include "modules/buff/buff_tracker_module.hpp"
#include "modules/camera_device.hpp"
#include "modules/cboard_device.hpp"
#include "modules/uart_module.hpp"
#include "tact/tact.hpp"

namespace auto_buff_debug_app
{

struct Application : tact::Application<>
{
  std::string config_path;

  modules::CBoardDevice<Application> cboard;
  modules::CameraDevice<Application, modules::SwitchToBuff> camera;
  modules::BuffDetectorModule<Application> buff_detector;
  modules::BuffTrackerModule<Application> buff_tracker;
  modules::UartModule<Application, modules::BuffToUart> uart;

  explicit Application(std::string path = {})
  : config_path(std::move(path)),
    cboard(*this, config_path),
    camera(*this, config_path),
    buff_detector(*this, config_path),
    buff_tracker(*this, config_path),
    uart(*this)
  {}
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application, modules::SwitchToBuff>,
    modules::BuffDetectorModule<Application>,
    modules::BuffTrackerModule<Application>,
    modules::UartModule<Application, modules::BuffToUart>>(),
  "auto_buff_debug 端口必须 1-1");

}  // namespace auto_buff_debug_app

#endif  // APPS_AUTO_BUFF_DEBUG_APPLICATION_HPP
