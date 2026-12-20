#ifndef AUTO_AIM_TRACKER_TRACK_PARAMS_HPP
#define AUTO_AIM_TRACKER_TRACK_PARAMS_HPP

#include <vector>

#include "methods/tracker/track_state.hpp"

namespace auto_aim
{

/// 一种兵种的 EKF 初值。
struct RobotParams
{
  double radius = 0;
  int armor_num = 0;
  std::vector<double> p0;
};

/// 装甲板和能量机关共用的相机标定。
struct Calibration
{
  std::vector<double> R_gimbal2imubody;
  std::vector<double> R_camera2gimbal;
  std::vector<double> t_camera2gimbal;
  std::vector<double> camera_matrix;
  std::vector<double> distort_coeffs;
};

/// 跟踪与 PnP 标定。角度相关量由 assemble 换成弧度或矩阵。
struct TrackParams : Calibration
{
  int min_detect_count = 0;
  int max_temp_lost_count = 0;
  int outpost_max_temp_lost_count = 0;
  EkfParams ekf;
  RobotParams outpost;
  RobotParams base;
  RobotParams normal;
};

}  // namespace auto_aim

#endif  // AUTO_AIM_TRACKER_TRACK_PARAMS_HPP
