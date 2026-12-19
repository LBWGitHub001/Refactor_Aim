#ifndef AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP
#define AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP

#include <vector>

#include <yaml-cpp/yaml.h>

namespace auto_aim
{

/// 规划参数。偏置在 YAML 转换时从度换成弧度。
struct PlannerParams
{
  double yaw_offset = 0;
  double pitch_offset = 0;
  double fire_thresh = 0;
  double decision_speed = 0;
  double high_speed_delay_time = 0;
  double low_speed_delay_time = 0;
  double max_yaw_acc = 0;
  double max_pitch_acc = 0;
  std::vector<double> Q_yaw;
  std::vector<double> R_yaw;
  std::vector<double> Q_pitch;
  std::vector<double> R_pitch;
};

}  // namespace auto_aim

namespace YAML
{

template <>
struct convert<auto_aim::PlannerParams>
{
  static bool decode(const Node & node, auto_aim::PlannerParams & out)
  {
    if (!node.IsMap()) {
      return false;
    }
    out.yaw_offset = node["yaw_offset"].as<double>() / 57.3;
    out.pitch_offset = node["pitch_offset"].as<double>() / 57.3;
    out.fire_thresh = node["fire_thresh"].as<double>();
    out.decision_speed = node["decision_speed"].as<double>();
    out.high_speed_delay_time = node["high_speed_delay_time"].as<double>();
    out.low_speed_delay_time = node["low_speed_delay_time"].as<double>();
    out.max_yaw_acc = node["max_yaw_acc"].as<double>();
    out.max_pitch_acc = node["max_pitch_acc"].as<double>();
    out.Q_yaw = node["Q_yaw"].as<std::vector<double>>();
    out.R_yaw = node["R_yaw"].as<std::vector<double>>();
    out.Q_pitch = node["Q_pitch"].as<std::vector<double>>();
    out.R_pitch = node["R_pitch"].as<std::vector<double>>();
    return true;
  }
};

}  // namespace YAML

#endif  // AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP
