#ifndef MODULES_TRACKER_TRACK_STATE_HPP
#define MODULES_TRACKER_TRACK_STATE_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "methods/armor.hpp"
#include "methods/math/extended_kalman_filter.hpp"

namespace auto_aim
{

/// 18 维 EKF 的噪声。平移是 CA，偏航是角加速度驱动。
struct EkfParams
{
  double q_xyz_acc_var;  ///< 平移 CA 的 jerk 方差
  double q_yaw_acc_var;  ///< 角加速度方差
  double r_yaw;          ///< yaw 观测噪声
  double r_pitch;        ///< pitch 观测噪声
  double r_dist_base;    ///< 距离观测噪声基础值
  /// 距离通道方差系数，方差取 r_dist_k·d⁴。取负表示沿用旧公式。
  double r_dist_k = -1.0;
  /// 切板帧板朝向观测噪声放大倍数。
  double r_yaw_adaptive_factor = 50.0;
  bool enable_ego_acc = false;
  double m_ax = 10.0;
  double m_ay = 10.0;
  bool outpost_anchor_enabled = true;
  int outpost_anchor_min_count = 5;
  double outpost_anchor_sigma_gate = 3.0;
};

/// 跟踪器的滤波状态。规划线程只预测自己的副本，不修改跟踪线程的状态。
///
/// 状态布局：x vx ax y vy ay z vz az yaw w r1 r2 r3 r4 h1 h2 h3。
/// 每块板有独立半径；非前哨站用 h1..h3 表示相对 0 号板的高度差。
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

  /// 覆盖前哨站档位定锚开关和门限。
  void set_outpost_anchor_params(bool enabled, int min_count, double sigma_gate);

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

  /// 锁定后槽位到档位的冻结映射，0 低 / 1 中 / 2 高。
  std::array<int, 3> outpost_lvl_slot_{{0, 1, 2}};
  bool outpost_anchor_enabled_ = true;
  bool outpost_anchor_locked_ = false;
  std::array<int, 3> outpost_slot_count_{{0, 0, 0}};
  std::array<double, 3> outpost_slot_mean_{{0, 0, 0}};
  std::array<double, 3> outpost_slot_var_{{0, 0, 0}};
  int outpost_anchor_min_count_ = 5;
  double outpost_anchor_sigma_gate_ = 3.0;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle
  /// 前哨站：累积各槽位板心高度，三槽可分后一次性锁定档位。
  void update_outpost_level(const Armor & armor, int id);

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // MODULES_TRACKER_TRACK_STATE_HPP
