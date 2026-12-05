#ifndef APPS_MT_STANDARD_APPLICATION_HPP
#define APPS_MT_STANDARD_APPLICATION_HPP

#include <string>
#include <utility>

#include "modules/aim_module.hpp"
#include "modules/buff/buff_detector_module.hpp"
#include "modules/buff/buff_tracker_module.hpp"
#include "modules/camera_device.hpp"
#include "modules/camera_switch_module.hpp"
#include "modules/cboard_device.hpp"
#include "modules/detector_module.hpp"
#include "modules/tracker_module.hpp"
#include "modules/uart_module.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

namespace mt_standard_app
{

struct Application : tact::Application<>
{
  using ImageRoute = tact::DataFanout<
    Application,
    types::ImageFrame,
    modules::SwitchToRoute,
    modules::RouteCtrl,
    modules::SwitchToAim,
    modules::SwitchToBuff>;
  using CmdRoute = tact::DataSelector<
    Application,
    modules::CommandPacket,
    modules::CmdToUart,
    modules::CmdSelCtrl,
    modules::AimToUart,
    modules::BuffToUart>;

  std::string config_path;

  modules::CBoardDevice<Application> cboard;
  modules::CameraDevice<Application, modules::CamToSwitch> camera;
  modules::CameraSwitchModule<Application> camera_switch;
  ImageRoute image_route;
  modules::DetectorModule<Application, modules::SwitchToAim> detector;
  modules::TrackerModule<Application> tracker;
  modules::AimModule<Application, modules::AimToUart> aim;
  modules::BuffDetectorModule<Application> buff_detector;
  modules::BuffTrackerModule<Application> buff_tracker;
  CmdRoute cmd_route;
  modules::UartModule<Application, modules::CmdToUart> uart;

  explicit Application(std::string path = {})
  : config_path(std::move(path)),
    cboard(*this, config_path),
    camera(*this, config_path),
    camera_switch(*this),
    image_route(*this),
    detector(*this, config_path),
    tracker(*this, config_path),
    aim(*this, config_path),
    buff_detector(*this, config_path),
    buff_tracker(*this, config_path),
    cmd_route(*this),
    uart(*this)
  {}
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application, modules::CamToSwitch>,
    modules::CameraSwitchModule<Application>,
    Application::ImageRoute,
    Application::CmdRoute,
    modules::DetectorModule<Application, modules::SwitchToAim>,
    modules::TrackerModule<Application>,
    modules::AimModule<Application, modules::AimToUart>,
    modules::BuffDetectorModule<Application>,
    modules::BuffTrackerModule<Application>,
    modules::UartModule<Application, modules::CmdToUart>>(),
  "mt_standard 端口必须 1-1");

}  // namespace mt_standard_app

#endif  // APPS_MT_STANDARD_APPLICATION_HPP
