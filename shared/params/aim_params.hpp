#pragma once

#include <optional>
#include <string>
#include <yaml-cpp/yaml.h>

namespace modules
{
struct AimParamsTopic
{
};
/// 参数服务器一次性解析，角度偏置统一使用弧度。
struct AimParams
{
  double yaw_offset{};
  double pitch_offset{};
  double comming_angle{};
  double leaving_angle{};
  double high_speed_delay_time{};
  double low_speed_delay_time{};
  double decision_speed{};
  double first_tolerance{};
  double second_tolerance{};
  double judge_distance{};
  bool auto_fire{};
  std::optional<double> left_yaw_offset, right_yaw_offset;
};
}  // namespace modules

namespace YAML
{
template <>
struct convert<modules::AimParams>
{
  static bool decode(const Node & node, modules::AimParams & out)
  {
    out.yaw_offset = node["yaw_offset"].as<double>() / 57.3;
    out.pitch_offset = node["pitch_offset"].as<double>() / 57.3;
    out.comming_angle = node["comming_angle"].as<double>() / 57.3;
    out.leaving_angle = node["leaving_angle"].as<double>() / 57.3;
    out.high_speed_delay_time = node["high_speed_delay_time"].as<double>();
    out.low_speed_delay_time = node["low_speed_delay_time"].as<double>();
    out.decision_speed = node["decision_speed"].as<double>();
    out.first_tolerance = node["first_tolerance"].as<double>() / 57.3;
    out.second_tolerance = node["second_tolerance"].as<double>() / 57.3;
    out.judge_distance = node["judge_distance"].as<double>();
    out.auto_fire = node["auto_fire"].as<bool>();
    if (node["left_yaw_offset"] && node["right_yaw_offset"]) {
      out.left_yaw_offset = node["left_yaw_offset"].as<double>() / 57.3;
      out.right_yaw_offset = node["right_yaw_offset"].as<double>() / 57.3;
    }
    return true;
  }
};
}  // namespace YAML
