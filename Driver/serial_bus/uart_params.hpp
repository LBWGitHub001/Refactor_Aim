#ifndef MODULES_UART_UART_PARAMS_HPP
#define MODULES_UART_UART_PARAMS_HPP

#include <string>

#include <yaml-cpp/yaml.h>

namespace io
{

/// UART 串口参数。由 Initial 从 YAML 根节点读出后写入总线。
struct UartParams
{
  std::string com_port;
  int baud_rate = 115200;
};

}  // namespace io

namespace YAML
{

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

#endif  // MODULES_UART_UART_PARAMS_HPP
