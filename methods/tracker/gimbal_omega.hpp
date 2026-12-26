#ifndef AUTO_AIM__GIMBAL_OMEGA_HPP
#define AUTO_AIM__GIMBAL_OMEGA_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>

#include "tools/math_tools.hpp"

namespace auto_aim
{

/// 通过相邻两帧云台到世界系的旋转矩阵差分估算云台俯仰/偏航角速度（含指数衰减保持）。
class GimbalOmegaEstimator
{
public:
  void reset()
  {
    last_R_ = Eigen::Matrix3d::Identity();
    last_t_ = {};
    has_last_ = false;
    omega_yaw_ = 0.0;
    omega_pitch_ = 0.0;
  }

  void update(const Eigen::Matrix3d & R_curr, std::chrono::steady_clock::time_point t)
  {
    if (!has_last_) {
      last_R_ = R_curr;
      last_t_ = t;
      has_last_ = true;
      omega_yaw_ = 0.0;
      omega_pitch_ = 0.0;
      return;
    }

    const double dt = tools::delta_time(t, last_t_);
    last_t_ = t;
    if (dt <= 1e-4 || dt > 0.1) {
      last_R_ = R_curr;
      omega_yaw_ = 0.0;
      omega_pitch_ = 0.0;
      return;
    }

    const Eigen::Matrix3d dR = last_R_.transpose() * R_curr;
    last_R_ = R_curr;
    const Eigen::AngleAxisd aa(dR);
    double wy = 0.0;
    double wp = 0.0;
    if (std::isfinite(aa.angle()) && aa.angle() >= 1e-9) {
      const Eigen::Vector3d w = aa.axis() * (aa.angle() / dt);
      wy = std::min(12.0, std::abs(w.z()));
      wp = std::min(12.0, std::abs(w.y()));
    }
    omega_yaw_ = std::max(wy, 0.5 * omega_yaw_);
    omega_pitch_ = std::max(wp, 0.5 * omega_pitch_);
  }

  double omega_yaw() const { return omega_yaw_; }
  double omega_pitch() const { return omega_pitch_; }

private:
  Eigen::Matrix3d last_R_ = Eigen::Matrix3d::Identity();
  std::chrono::steady_clock::time_point last_t_{};
  bool has_last_ = false;
  double omega_yaw_ = 0.0;
  double omega_pitch_ = 0.0;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__GIMBAL_OMEGA_HPP
