#ifndef AUTO_AIM__KALMAN_MARKERS_HPP
#define AUTO_AIM__KALMAN_MARKERS_HPP

#include <Eigen/Core>
#include <vector>

#include <omniscope/marker.hpp>

#include "methods/tracker/track_state.hpp"

namespace tools::viz
{

/// TrackState EKF 的可视化。几何与原来一致，图元用 OmniScope Marker（含板数减少时清理）。
std::vector<omniscope::Marker> kalman_markers(const auto_aim::TrackState & target);

/// 清空 Kalman 中心、速度、角速度、装甲板与辐射线 Marker。
std::vector<omniscope::Marker> kalman_markers_clear();

/// 三维弹道曲线与可选预测命中点 Marker（`pitch_up` 抬头为正，与 `plan.pitch` 同号）。
std::vector<omniscope::Marker> ballistics_markers(
  double yaw, double pitch_up, double bullet_speed, double dist,
  const Eigen::Vector4d * aim_xyza = nullptr);

/// 清空三维弹道曲线与命中点 Marker。
std::vector<omniscope::Marker> ballistics_markers_clear();

}  // namespace tools::viz

#endif
