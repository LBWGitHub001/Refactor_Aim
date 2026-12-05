#ifndef TYPES_GIMBAL_POSE_HPP
#define TYPES_GIMBAL_POSE_HPP

#include <chrono>

#include <Eigen/Geometry>

namespace types
{

struct GimbalPose
{
  Eigen::Quaterniond q{1, 0, 0, 0};
  std::chrono::steady_clock::time_point timestamp{};
  double bullet_speed = 0;
  double yaw = 0;
  double pitch = 0;
};

}  // namespace types

#endif  // TYPES_GIMBAL_POSE_HPP
