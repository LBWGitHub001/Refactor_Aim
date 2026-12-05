#ifndef IO_GIMBAL_GIMBAL_PARAMS_HPP
#define IO_GIMBAL_GIMBAL_PARAMS_HPP

#include <string>

#include <yaml-cpp/yaml.h>

namespace io
{

/// 串口云台参数。由 Initial 从 YAML 根节点读出后写入总线。
struct GimbalParams
{
  std::string com_port;
};

}  // namespace io

namespace YAML
{

template <>
struct convert<io::GimbalParams>
{
  static bool decode(const Node & node, io::GimbalParams & out)
  {
    if (!node.IsMap()) {
      return false;
    }
    out.com_port = node["com_port"].as<std::string>();
    return true;
  }
};

}  // namespace YAML

#endif  // IO_GIMBAL_GIMBAL_PARAMS_HPP
