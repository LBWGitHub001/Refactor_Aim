#ifndef AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP
#define AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP

#include <string>
#include <vector>

#include "methods/params/ballistics_params.hpp"

namespace auto_aim
{

/// 规划参数。偏置和角度阈值由 assemble 从度换成弧度。
struct PlannerParams
{
  double yaw_offset = 0.0;
  double pitch_offset = 0.0;

  // 旧固定阈值；当 fire_thresh_linear <= 0 时生效，保留向后兼容
  double fire_thresh = 0.0035;
  // 动态开火阈值：fire_thresh_linear / max(dist, fire_dist_min) 夹在 [min, max]
  double fire_thresh_linear = -1.0;
  double fire_dist_min = 0.5;
  double fire_thresh_min = 0.003;
  double fire_thresh_max = 0.06;

  double decision_speed = 7.0;
  double high_speed_delay_time = 0.04;
  double low_speed_delay_time = 0.04;
  double feeder_delay_time = 0.04;

  double max_yaw_acc = 50.0;
  double max_pitch_acc = 100.0;
  std::vector<double> Q_yaw;
  std::vector<double> R_yaw;
  std::vector<double> Q_pitch;
  std::vector<double> R_pitch;

  // k-skip 跳板调度参数
  bool k_skip_enabled = true;
  double lock_alpha_rad = 32.0 / 57.3;
  double k_skip_w_u = 0.3;
  double k_skip_w_wait = 0.25;
  double k_skip_switch_penalty = 0.05;
  double yaw_tol_linear = 0.0675;

  // 可配置控制指令发送频率与 MPC 求解频率
  double control_send_hz = 500.0;  // 给下位机发送控制指令的频率 [Hz]
  double mpc_solve_hz = 100.0;     // 完整 k-skip MPC 求解频率 [Hz]

  // 可选多项式弹道表（空或 "rk4" 表示内置解析解/RK4）
  BallisticsParams ballistics;
};

}  // namespace auto_aim

#endif  // AUTO_AIM_PLANNER_PLANNER_PARAMS_HPP
