#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "modules/armor.hpp"
#include "tools/extended_kalman_filter.hpp"
#include "modules/hardware/protocol.hpp"
namespace auto_aim
{

struct EkfParams {
  double q_xyz_acc_var;  // Q 矩阵：位置/速度加速度方差
  double q_yaw_acc_var;  // Q 矩阵：角加速度方差
  double r_yaw;          // R 矩阵：yaw 观测噪声
  double r_pitch;        // R 矩阵：pitch 观测噪声
  double r_dist_base;    // R 矩阵：距离观测噪声基础值
  bool enable_ego_acc = false;
  double m_ax = 10.0;
  double m_ay = 10.0;
};

class Target
{
public:
  ArmorName name;
  ArmorType armor_type;
  ArmorPriority priority;
  bool jumped;
  int last_id;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, EkfParams ekf_params);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  /// 仅供跟踪线程调用，控制量只在本次预测生效。
  /// @param t 图像采集时刻
  /// @param acc 已取负的世界系水平补偿量，单位 m/s²
  void predict(std::chrono::steady_clock::time_point t, const std::optional<Eigen::Vector2d> & acc);
  void update(const Armor & armor, std::optional<io::ChassisState> cs = std::nullopt);

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  void predict_step(double dt, const std::optional<Eigen::Vector2d> & acc);
  void control(double dt, const Eigen::Vector2d & acc);
  int armor_num_;
  int switch_count_;
  int update_count_;

  bool is_switch_, is_converged_;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;
  EkfParams ekf_params_;

  void update_ypda(const Armor & armor, int id,std::optional<io::ChassisState> cs);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP