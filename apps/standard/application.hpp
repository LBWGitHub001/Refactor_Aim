#ifndef APPS_STANDARD_APPLICATION_HPP
#define APPS_STANDARD_APPLICATION_HPP

#include <string>
#include <utility>

#include "modules/aim_module.hpp"
#include "modules/camera_device.hpp"
#include "modules/cboard_device.hpp"
#include "modules/detector_module.hpp"
#include "modules/tracker_module.hpp"
#include "modules/uart_module.hpp"
#include "tact/tact.hpp"

namespace standard_app
{

struct Application : tact::Application<>
{
  std::string config_path;

  modules::CBoardDevice<Application> cboard;
  modules::CameraDevice<Application, modules::CamToDet> camera;
  modules::DetectorModule<Application, modules::CamToDet> detector;
  modules::TrackerModule<Application> tracker;
  modules::AimModule<Application, modules::AimToUart> aim;
  modules::UartModule<Application, modules::AimToUart> uart;

  explicit Application(std::string path = {})
  : config_path(std::move(path)),
    cboard(*this, config_path),
    camera(*this, config_path),
    detector(*this, config_path),
    tracker(*this, config_path),
    aim(*this, config_path),
    uart(*this)
  {}
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application, modules::CamToDet>,
    modules::DetectorModule<Application, modules::CamToDet>,
    modules::TrackerModule<Application>,
    modules::AimModule<Application, modules::AimToUart>,
    modules::UartModule<Application, modules::AimToUart>>(),
  "standard 端口必须 1-1");

}  // namespace standard_app

#endif  // APPS_STANDARD_APPLICATION_HPP
