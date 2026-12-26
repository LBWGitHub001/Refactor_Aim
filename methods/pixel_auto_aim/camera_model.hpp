#ifndef METHODS_PIXEL_AUTO_AIM_CAMERA_MODEL_HPP
#define METHODS_PIXEL_AUTO_AIM_CAMERA_MODEL_HPP

#include <Eigen/Dense>  // 必须在 opencv2/core/eigen.hpp 之前
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <vector>

#include "methods/params/track_params.hpp"
#include "methods/pixel_auto_aim/types.hpp"

namespace pixel_auto_aim
{

struct ProjectedPoint
{
  Eigen::Vector2d uv = Eigen::Vector2d::Zero();
  Eigen::Vector3d p_cam = Eigen::Vector3d::Zero();
  bool valid = false;
};

struct InitialArmorPose
{
  Eigen::Vector3d xyz_world = Eigen::Vector3d::Zero();
  double yaw_world = 0.0;
  bool valid = false;
};

/// 封装 3 跳外参链 + 去畸变 + 无畸变针孔投影 + 单次 IPPE PnP 初始化器。
class PixelCameraModel
{
public:
  PixelCameraModel() = default;
  explicit PixelCameraModel(const auto_aim::Calibration & calib);

  void apply_calibration(const auto_aim::Calibration & calib);
  void set_imu_quaternion(const Eigen::Quaterniond & q_imu);

  bool calibrated() const { return calibrated_; }
  double fx() const { return fx_; }
  double fy() const { return fy_; }
  double cx() const { return cx_; }
  double cy() const { return cy_; }

  const Eigen::Matrix3d & R_gimbal2world() const { return R_g2w_; }
  const Eigen::Matrix3d & R_camera2world() const { return R_c2w_; }
  const Eigen::Matrix3d & R_world2camera() const { return R_w2c_; }
  const Eigen::Vector3d & camera_position_world() const { return t_c_in_w_; }

  Eigen::Vector2d undistort_point(const cv::Point2f & pt) const;
  std::vector<Eigen::Vector2d> undistort_points(const std::vector<cv::Point2f> & pts) const;

  ProjectedPoint project_world_point(const Eigen::Vector3d & p_world) const;
  Eigen::Matrix<double, 2, 3> project_jacobian(const Eigen::Vector3d & p_cam) const;

  /// 仅在首次建轨时调用一次 IPPE PnP，按深度→重投影误差→|roll| 最小选唯一合法解。
  InitialArmorPose solve_initial_pnp(const PixelArmor2d & armor) const;

private:
  bool calibrated_ = false;
  double fx_ = 1.0;
  double fy_ = 1.0;
  double cx_ = 0.0;
  double cy_ = 0.0;

  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;

  Eigen::Matrix3d R_g2i_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R_c2g_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_c2g_ = Eigen::Vector3d::Zero();

  Eigen::Matrix3d R_g2w_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R_c2w_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R_w2c_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_c_in_w_ = Eigen::Vector3d::Zero();
};

}  // namespace pixel_auto_aim

#endif  // METHODS_PIXEL_AUTO_AIM_CAMERA_MODEL_HPP
