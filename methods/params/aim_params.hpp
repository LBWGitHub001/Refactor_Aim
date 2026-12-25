#ifndef METHODS_PARAMS_AIM_PARAMS_HPP
#define METHODS_PARAMS_AIM_PARAMS_HPP

#include <optional>

#include "methods/params/ballistics_params.hpp"

namespace modules
{

/// 瞄准与射击参数。角度偏置由 assemble 换成弧度。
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
  auto_aim::BallisticsParams ballistics;
};

}  // namespace modules

#endif  // METHODS_PARAMS_AIM_PARAMS_HPP
