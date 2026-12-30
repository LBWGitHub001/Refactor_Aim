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
#include "methods/math/imm_filter.hpp"

namespace auto_aim
{

/// CV(15) + Singer-CA(18) IMM 参数，保留 Refactor_Aim 的 ego_acc 与前哨站定锚参数。
struct EkfParams
{
  double q_yaw_acc_var = 48.0;  ///< 角加速度方差
  double r_yaw = 3.0e-5;        ///< yaw 观测噪声方差
  double r_pitch = 3.0e-5;      ///< pitch 观测噪声方差
  double r_dist_base = 1.4e-1;  ///< 1.5m 正对距离观测基准方差
  double r_angle_base = 1.4e-1; ///< 装甲板朝向角观测基准方差

  // 兼容旧配置的字段（新自适应噪声由 blur_* 与 r_dist_base/r_angle_base 驱动）
  double r_dist_k = -1.0;
  double r_yaw_adaptive_factor = 50.0;

  // CV + Singer-CA IMM（始终启用）
  double imm_q_jerk = 170.0;
  double imm_q_xyz = 0.02;
  double imm_q_yaw_ca = 48.0;
  double imm_pi_cv = 0.96;
  double imm_pi_ca = 0.955;
  double imm_mu_cv = 0.6;
  double imm_p0_accel = 20.0;
  double imm_ca_tau = 0.30;
  double imm_ca_tau_pred = 0.10;
  bool imm_use_lik_r = false;
  double imm_huber_k = 2.7;
  double imm_accel_retention = 1.0;

  // 运动模糊与云台快扫自适应观测噪声
  double blur_exposure_s = 0.004;
  double blur_dist_k = 24.0;
  double blur_dist_yaw_ratio = 0.50;
  double blur_ang_k = 0.0055;

  // 底盘自车加速度补偿（waggle）
  bool enable_ego_acc = false;
  double m_ax = 10.0;
  double m_ay = 10.0;

  // 前哨站三档统计定锚
  bool outpost_anchor_enabled = true;
  int outpost_anchor_min_count = 5;
  double outpost_anchor_sigma_gate = 3.0;
};

/// 跟踪器的滤波状态。
/// 状态布局：
///   CV(15): x vx y vy z vz yaw w r0 r1 r2 r3 h1 h2 h3
///   CA(18): x vx y vy z vz yaw w r0 r1 r2 r3 h1 h2 h3 ax ay az
class TrackState
{
public:
  struct TrackDebugState
  {
    bool is_switch = false;
    bool converged = false;
    int last_id = 0;
    int armor_num = 0;
    int update_count = 0;
    int switch_count = 0;
  };

  struct OutpostDebugState
  {
    bool enabled = true;
    bool locked = false;
    std::array<int, 3> lvl_slot{{0, 1, 2}};
    std::array<int, 3> slot_count{{0, 0, 0}};
    std::array<double, 3> slot_mean{{0, 0, 0}};
    int last_obs_id = -1;
    double last_e_z = 0.0;
    double sigma_gate = 3.0;
  };

  struct MatchedArmor
  {
    const Armor * armor = nullptr;
    int id = -1;
    double cost = 0.0;
  };

  ArmorName name = ArmorName::not_armor;
  ArmorType armor_type = ArmorType::small;
  ArmorPriority priority = ArmorPriority::fifth;
  bool jumped = false;
  int last_id = 0;

  TrackState() = default;
  TrackState(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, EkfParams ekf_params);
  TrackState(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  void predict(std::chrono::steady_clock::time_point t, const std::optional<Eigen::Vector2d> & acc);

  bool update(const Armor & armor);
  void update(const Armor & armor, int id);
  bool update(
    const std::vector<const Armor *> & armors, bool is_fallback = false,
    std::vector<MatchedArmor> * matched_out = nullptr);

  const std::vector<int> & last_matched_ids() const { return last_matched_ids_; }
  void set_gimbal_omega(double omega_yaw, double omega_pitch);

  /// 纯查询 MMSE 未来状态预测（不修改滤波器状态与协方差）。
  Eigen::VectorXd state_at(double dt) const;
  std::chrono::steady_clock::time_point timestamp() const { return t_; }

  Eigen::VectorXd ekf_x() const;
  const modules::math::ExtendedKalmanFilter & ekf() const;
  Eigen::Vector2d imm_mu() const { return imm_.mu(); }
  CvCaImm::Diagnostics imm_diagnostics() const { return imm_.diagnostics(); }
  Eigen::Vector3d imm_accel() const { return imm_.ca_accel(); }
  Eigen::Vector3d imm_accel_var() const { return imm_.ca_accel_var(); }

  std::vector<Eigen::Vector4d> armor_xyza_list() const;
  std::vector<Eigen::Vector4d> armor_xyza(const Eigen::VectorXd & x) const;

  void set_outpost_anchor_params(bool enabled, int min_count, double sigma_gate);
  TrackDebugState track_debug_state() const;
  OutpostDebugState outpost_debug_state() const;

  bool diverged() const;
  bool bad_converge() const;
  bool convergened();

  /// 仅用于单元测试设置稳态收敛状态，避免 #define private public。
  void force_converged_for_test(int update_count = 20);

  /// 由外部独立跟踪算法（如纯 2D 像素域 EKF）导出只读运动学快照，供下游 Planner / DebugViz 复用。
  /// 不影响 TrackState 既有滤波逻辑。
  static TrackState from_kinematic_state(
    const Eigen::Matrix<double, 15, 1> & x15, const Eigen::Matrix<double, 15, 1> & p_diag,
    std::chrono::steady_clock::time_point t, int armor_num, ArmorName name, ArmorType armor_type,
    ArmorPriority priority, int update_count, bool converged);

  bool isinit = false;
  bool checkinit();

private:
  void predict_step(double dt, const std::optional<Eigen::Vector2d> & acc);
  void publish_imm(const modules::math::ExtendedKalmanFilter * diagnostics);

  std::pair<double, double> depth_noise_terms(double dist, double angle_err) const;
  std::pair<double, double> bearing_noise_var() const;
  double bearing_nis_ca(const Armor & armor, int id) const;
  std::vector<MatchedArmor> match_armors(
    const std::vector<const Armor *> & valid_armors, bool is_fallback, bool converged) const;

  void apply_armor_update(const Armor & armor, int id);
  void update_ypda(const Armor & armor, int id);
  void update_outpost_level(const Armor & armor, int id);
  void clamp_geometry(Eigen::VectorXd & x) const;

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;

  int armor_num_ = 0;
  int switch_count_ = 0;
  int update_count_ = 0;
  int missed_frames_ = 0;
  std::vector<int> last_matched_ids_;
  std::vector<int> prev_matched_ids_;

  std::array<int, 3> outpost_lvl_slot_{{0, 1, 2}};
  bool outpost_anchor_enabled_ = true;
  bool outpost_anchor_locked_ = false;
  std::array<int, 3> outpost_slot_count_{{0, 0, 0}};
  std::array<double, 3> outpost_slot_mean_{{0, 0, 0}};
  std::array<double, 3> outpost_slot_var_{{0, 0, 0}};
  int outpost_last_obs_id_ = -1;
  double outpost_last_e_z_ = 0.0;
  int outpost_anchor_min_count_ = 5;
  double outpost_anchor_sigma_gate_ = 3.0;

  bool is_switch_ = false;
  bool is_converged_ = false;

  modules::math::ExtendedKalmanFilter ekf_;
  CvCaImm imm_;
  std::chrono::steady_clock::time_point t_{};
  EkfParams ekf_params_{};
  double gimbal_omega_yaw_ = 0.0;
  double gimbal_omega_pitch_ = 0.0;
};

}  // namespace auto_aim

#endif  // MODULES_TRACKER_TRACK_STATE_HPP
