#pragma once

#include <yaml-cpp/yaml.h>

#include "Driver/usbcamera/usbcamera.hpp"
#include "shared/armor.hpp"

namespace modules
{
struct SentryParamsTopic
{
};
/// 哨兵全向相机的采集和标定参数，禁止用其他机器人标定值补缺。
struct SentryParams
{
  io::USBCameraParams camera;
  double fov_h{}, fov_v{}, new_fov_h{}, new_fov_v{}, mode{};
  auto_aim::Color enemy{};
};
}  // namespace modules

namespace YAML
{
template <>
struct convert<modules::SentryParams>
{
  static bool decode(const Node & node, modules::SentryParams & out)
  {
    out.camera.image_width = node["image_width"].as<double>();
    out.camera.image_height = node["image_height"].as<double>();
    out.camera.usb_exposure = node["usb_exposure"].as<double>();
    out.camera.usb_frame_rate = node["usb_frame_rate"].as<double>();
    out.camera.usb_gamma = node["usb_gamma"].as<double>();
    out.camera.usb_gain = node["usb_gain"].as<double>();
    out.fov_h = node["fov_h"].as<double>();
    out.fov_v = node["fov_v"].as<double>();
    out.new_fov_h = node["new_fov_h"].as<double>();
    out.new_fov_v = node["new_fov_v"].as<double>();
    out.mode = node["mode"].as<double>();
    out.enemy = node["enemy_color"].as<std::string>() == "red" ? auto_aim::red : auto_aim::blue;
    return true;
  }
};
}  // namespace YAML
