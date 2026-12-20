#ifndef AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP
#define AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP

#include <vector>

namespace auto_aim
{

/// 规划参数。偏置由 assemble 从度换成弧度。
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

#endif  // AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP
