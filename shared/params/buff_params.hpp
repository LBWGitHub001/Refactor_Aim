#pragma once

#include <yaml-cpp/yaml.h>

namespace modules
{
struct BuffParamsTopic
{
};
/// 参数服务器一次性解析，角度偏置统一使用弧度。
struct BuffParams
{
  double yaw_offset{};
  double pitch_offset{};
  double fire_gap_time{};
  double predict_time{};
};
}  // namespace modules

namespace YAML
{
template <>
struct convert<modules::BuffParams>
{
  static bool decode(const Node & node, modules::BuffParams & out)
  {
    out.yaw_offset = node["yaw_offset"].as<double>() / 57.3;
    out.pitch_offset = node["pitch_offset"].as<double>() / 57.3;
    out.fire_gap_time = node["fire_gap_time"].as<double>();
    out.predict_time = node["predict_time"].as<double>();
    return true;
  }
};
}  // namespace YAML
