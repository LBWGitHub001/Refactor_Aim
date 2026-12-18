#ifndef IO_CAMERA_CAMERA_PARAMS_HPP
#define IO_CAMERA_CAMERA_PARAMS_HPP

#include <string>

#include <yaml-cpp/yaml.h>

namespace io
{

/// 相机设备参数。由 Initial 从 YAML 根节点读出后写入总线。
struct CameraParams
{
  std::string camera_name;
  double exposure_ms = 0;
  double gain = 0;
  std::string vid_pid;
  double gamma = 0;
};

}  // namespace io

namespace YAML
{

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
    if (out.camera_name == "mindvision") {
      out.gamma = node["gamma"].as<double>();
    } else {
      out.gain = node["gain"].as<double>();
    }
    out.vid_pid = node["vid_pid"].as<std::string>();
    return true;
  }
};

}  // namespace YAML

#endif  // IO_CAMERA_CAMERA_PARAMS_HPP
