#pragma once

#include <yaml-cpp/yaml.h>

#include "Driver/hikCamera/camera_params.hpp"
#include "Driver/serial_bus/uart_params.hpp"

namespace YAML
{

/// 从项目配置读取海康相机的曝光、增益和设备标识。
template <>
struct convert<io::CameraParams>
{
  static bool decode(const Node & node, io::CameraParams & out)
  {
    if (!node.IsMap()) {
      return false;
    }
    out.camera_name = node["camera_name"].as<std::string>();
    out.exposure_ms = node["exposure_ms"].as<double>();
    out.gain = node["gain"].as<double>();
    out.vid_pid = node["vid_pid"].as<std::string>();
    return true;
  }
};

/// 从项目配置读取串口设备路径和波特率。
template <>
struct convert<io::UartParams>
{
  static bool decode(const Node & node, io::UartParams & out)
  {
    if (!node.IsMap()) {
      return false;
    }
    out.com_port = node["com_port"].as<std::string>();
    // 现网 yaml 只有 com_port，缺 baud_rate 时与旧云台一致用 115200。
    out.baud_rate = node["baud_rate"] ? node["baud_rate"].as<int>() : 115200;
    return true;
  }
};
}  // namespace YAML
