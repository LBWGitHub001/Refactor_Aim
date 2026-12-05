#ifndef APPS_SENTRY_APPLICATION_HPP
#define APPS_SENTRY_APPLICATION_HPP

#include <string>
#include <utility>

#include "modules/aim_module.hpp"
#include "modules/camera_device.hpp"
#include "modules/cboard_device.hpp"
#include "modules/detector_module.hpp"
#include "modules/omni/omni_det_module.hpp"
#include "modules/tracker_module.hpp"
#include "modules/uart_module.hpp"
#include "modules/usb_camera_device.hpp"
#include "tact/tact.hpp"

namespace sentry_app
{

struct Application : tact::Application<>
{
  std::string config_path;

  modules::CBoardDevice<Application> cboard;
  modules::CameraDevice<Application, modules::CamToDet> camera;
  modules::UsbCameraDevice<Application, modules::Usb0ToDet, 0> usb0;
  modules::UsbCameraDevice<Application, modules::Usb1ToDet, 1> usb1;
  modules::DetectorModule<Application, modules::CamToDet> detector;
  modules::OmniDetModule<Application, modules::Usb0ToDet, modules::Omni0Latest, 0> omni0;
  modules::OmniDetModule<Application, modules::Usb1ToDet, modules::Omni1Latest, 1> omni1;
  modules::TrackerModule<Application> tracker;
  modules::AimModule<Application, modules::AimToUart> aim;
  modules::UartModule<Application, modules::AimToUart> uart;

  explicit Application(std::string path = {})
  : config_path(std::move(path)),
    cboard(*this, config_path),
    camera(*this, config_path),
    usb0(*this, config_path, "video0"),
    usb1(*this, config_path, "video2"),
    detector(*this, config_path),
    omni0(*this, config_path),
    omni1(*this, config_path),
    tracker(*this, config_path),
    aim(*this, config_path),
    uart(*this)
  {}
};

static_assert(
  tact::check_application<
    modules::CameraDevice<Application, modules::CamToDet>,
    modules::UsbCameraDevice<Application, modules::Usb0ToDet, 0>,
    modules::UsbCameraDevice<Application, modules::Usb1ToDet, 1>,
    modules::DetectorModule<Application, modules::CamToDet>,
    modules::OmniDetModule<Application, modules::Usb0ToDet, modules::Omni0Latest, 0>,
    modules::OmniDetModule<Application, modules::Usb1ToDet, modules::Omni1Latest, 1>,
    modules::TrackerModule<Application>,
    modules::AimModule<Application, modules::AimToUart>,
    modules::UartModule<Application, modules::AimToUart>>(),
  "sentry 端口必须 1-1");

}  // namespace sentry_app

#endif  // APPS_SENTRY_APPLICATION_HPP
