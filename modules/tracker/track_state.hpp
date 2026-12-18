#ifndef MODULES_TRACKER_TRACK_STATE_HPP
#define MODULES_TRACKER_TRACK_STATE_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "modules/armor.hpp"
#include "modules/math/extended_kalman_filter.hpp"

namespace auto_aim
{

struct EkfParams
{
  double q_xyz_acc_var;  // Q 矩阵：位置/速度加速度方差
  double q_yaw_acc_var;  // Q 矩阵：角加速度方差
  double r_yaw;          // R 矩阵：yaw 观测噪声
  double r_pitch;        // R 矩阵：pitch 观测噪声
  double r_dist_base;    // R 矩阵：距离观测噪声基础值
  bool enable_ego_acc = false;
  double m_ax = 10.0;
  double m_ay = 10.0;
};

/// 跟踪器的滤波状态。规划线程只预测自己的副本，不修改跟踪线程的状态。
class TrackState
{
public:
  ArmorName name = ArmorName::not_armor;
  ArmorType armor_type = ArmorType::small;
  ArmorPriority priority = ArmorPriority::fifth;
  bool jumped = false;
  int last_id = 0;  // debug only

  TrackState() = default;
  TrackState(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, EkfParams ekf_params);
  TrackState(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  /// 仅供跟踪线程调用，控制量只在本次预测生效。
  /// @param t 图像采集时刻
  /// @param acc 已取负的世界系水平补偿量，单位 m/s²
  void predict(std::chrono::steady_clock::time_point t, const std::optional<Eigen::Vector2d> & acc);
  /// 用已关联到第 id 块板的观测做一次校正。
  void update(const Armor & armor, int id);

  Eigen::VectorXd ekf_x() const;
  const modules::math::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  void predict_step(double dt, const std::optional<Eigen::Vector2d> & acc);
  void control(double dt, const Eigen::Vector2d & acc);
  int armor_num_ = 0;
  int switch_count_ = 0;
  int update_count_ = 0;

  bool is_switch_ = false, is_converged_ = false;

  modules::math::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;
  EkfParams ekf_params_{};

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // MODULES_TRACKER_TRACK_STATE_HPP