#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <optional>
#include <vector>

#include "methods/params/planner_params.hpp"
#include "methods/tracker/track_state.hpp"
#include "third_party/tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

struct AimSample
{
  double yaw0 = 0.0;
  double pitch0 = 0.0;  // 向上为负（与 aim() / target_pitch 同号）
  double dist = 0.0;
};

struct Plan
{
  static constexpr int kInterpSteps = 6;  // HALF_HORIZON .. HALF_HORIZON + 5 (0..50ms)

  bool control = false;
  bool fire = false;
  float target_yaw = 0.0f;
  float target_pitch = 0.0f;  // 向上为负（与 aim() / pitch0 同号）
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float yaw_acc = 0.0f;
  float pitch = 0.0f;         // 向上为正（发给下位机；gs.pitch 向上为负）
  float pitch_vel = 0.0f;
  float pitch_acc = 0.0f;
  double yaw0 = 0.0;          // 最近板理想瞄准 yaw
  double pitch0 = 0.0;        // 最近板理想发射 pitch（向上为负）
  double dist = 0.0;          // 被瞄准装甲板水平距离 (m)
  double target_age = 0.0;    // 图像时间戳到规划时刻的管线滞后 (s)
  double delay_time = 0.0;    // 本拍选用的控制/机构延迟 (s)
  double fly_time = 0.0;      // 弹道飞行时间 (s)，含 feeder_delay_time
  double hit_dt = 0.0;        // 实际总预测提前量 base_dt + fly_time (s)
  bool center_valid = false;
  float center_yaw = 0.0f;
  float center_pitch = 0.0f;      // 向上为正（与 plan.pitch 同号）
  float center_yaw_vel = 0.0f;
  float center_pitch_vel = 0.0f;  // 向上为正
  int k_skip = 1;
  int shot_seq = 0;
  bool is_lock = true;
  bool fire_mpc = false;

  int interp_count = 0;
  std::array<float, kInterpSteps> traj_yaw{};        // rad, world frame
  std::array<float, kInterpSteps> traj_yaw_vel{};    // rad/s
  std::array<float, kInterpSteps> traj_yaw_acc{};    // rad/s^2
  std::array<float, kInterpSteps> traj_pitch{};      // rad, 向上为正（与 plan.pitch 同号）
  std::array<float, kInterpSteps> traj_pitch_vel{};  // rad/s
  std::array<float, kInterpSteps> traj_pitch_acc{};  // rad/s^2
};

class Planner
{
public:
  Eigen::Vector4d debug_xyza{0, 0, 0, 0};

  explicit Planner(const PlannerParams & params);

  /// 写回标量参数与弹道模型配置。Q/R/加速度约束在构造时装入 TinyMPC。
  void apply_params(const PlannerParams & params);

  Plan plan(TrackState target, double bullet_speed);
  Plan plan(std::optional<TrackState> target, double bullet_speed);
  Plan plan_at(const TrackState & target, double base_dt, double bullet_speed);
  Plan plan_now(const TrackState & target, double bullet_speed);

  /// 在上一次完整 MPC 解算的未来轨迹上按时间偏移做插值（yaw 包角线性，vel 线性，acc 零阶保持）。
  static Plan interpolate_plan(const Plan & base, double dt_since_mpc);

  /// 高频轻量刷新理想瞄准角 (yaw0, pitch0, dist)；k-skip 锁定生效时沿用 locked_plate_id_。
  std::optional<AimSample> plan_aim_now(const TrackState & target, double bullet_speed) const;
  std::optional<AimSample> plan_aim_at(
    const TrackState & target, double base_dt, double bullet_speed) const;

  /// 高频轻量刷新 yaw0；当 k-skip 锁定生效时沿用 locked_plate_id_ 避免回弹到被跳过板。
  std::optional<double> plan_yaw0(const TrackState & target, double bullet_speed) const;
  std::optional<double> plan_yaw0_at(
    const TrackState & target, double base_dt, double bullet_speed) const;

  double fire_thresh() const
  {
    return (fire_thresh_linear_ > 0.0) ? fire_thresh(3.0) : fire_thresh_;
  }

  double fire_thresh(double dist) const
  {
    if (fire_thresh_linear_ <= 0.0) return fire_thresh_;
    return std::clamp(
      fire_thresh_linear_ / std::max(dist, fire_dist_min_), fire_thresh_min_, fire_thresh_max_);
  }

  /// 统一开火门控：要求 control && fire（含 is_lock && fire_mpc），
  /// 并与 auto_aim_ 一致（target_pitch 与 gimbal_pitch 均抬头为负，取差）。
  bool can_fire(const Plan & plan, double gimbal_yaw, double gimbal_pitch) const;

  void reset_k_skip();

  double decision_speed() const { return decision_speed_; }
  double feeder_delay_time() const { return feeder_delay_time_; }
  std::optional<int> locked_plate_id() const { return locked_plate_id_; }

private:
  struct ArmorTrajTable
  {
    int armor_num = 0;
    std::vector<Eigen::Vector3d> center_xyz;
    std::vector<double> center_azim;
    std::vector<double> r_plate;
    std::vector<std::vector<double>> azim;
    std::vector<std::vector<double>> alpha;
    std::vector<std::vector<double>> dist;
    std::vector<std::vector<double>> z;
    std::vector<int> closest_id;
    double vyaw_eff = 0.0;
  };

  struct KSkipAnchor
  {
    int plate_id = 0;
    std::optional<int> prev_plate_id;
    bool is_future = false;
  };

  struct KSkipYawRef
  {
    Eigen::Matrix<double, 1, HORIZON> yaw_ref;
    std::vector<bool> lock_mask;
    std::vector<int> active_plates;
    std::vector<bool> in_hold;
  };

  struct KSkipEvalResult
  {
    int k_skip = 1;
    Eigen::Matrix<double, 2, HORIZON> x_yaw;
    Eigen::Matrix<double, 1, HORIZON - 1> u_yaw;
    KSkipYawRef ref;
  };

  struct SolverWorkSnapshot
  {
    Eigen::MatrixXd x;
    Eigen::MatrixXd u;
    Eigen::MatrixXd v;
    Eigen::MatrixXd vnew;
    Eigen::MatrixXd z;
    Eigen::MatrixXd znew;
    Eigen::MatrixXd g;
    Eigen::MatrixXd y;

    bool valid() const { return x.size() > 0; }
    static SolverWorkSnapshot capture(const TinySolver * solver);
    void restore(TinySolver * solver) const;
  };

  double yaw_offset_ = 0.0;
  double pitch_offset_ = 0.0;
  double fire_thresh_ = 0.0035;
  double fire_thresh_linear_ = -1.0;
  double fire_dist_min_ = 0.5;
  double fire_thresh_min_ = 0.003;
  double fire_thresh_max_ = 0.06;
  double low_speed_delay_time_ = 0.04;
  double high_speed_delay_time_ = 0.04;
  double decision_speed_ = 7.0;
  double feeder_delay_time_ = 0.04;
  double max_yaw_acc_ = 50.0;

  bool k_skip_enabled_ = true;
  double lock_alpha_rad_ = 32.0 / 57.3;
  double k_skip_w_u_ = 0.3;
  double k_skip_w_wait_ = 0.25;
  double k_skip_switch_penalty_ = 0.05;
  double yaw_tol_linear_ = 0.0675;

  std::optional<int> locked_plate_id_;
  std::optional<int> prev_plate_id_;
  bool anchor_is_future_ = false;
  int prev_k_ = 1;
  double w_filt_ = 0.0;
  bool k_skip_active_ = false;
  int shot_seq_ = 0;
  double lock_vyaw_sign_ = 0.0;

  TinySolver * yaw_solver_ = nullptr;
  TinySolver * pitch_solver_ = nullptr;

  void setup_yaw_solver(const PlannerParams & params);
  void setup_pitch_solver(const PlannerParams & params);
  void clear_lock_state();
  bool update_k_skip_active(int armor_num, double vyaw_eff);
  static void reset_solver_work(TinySolver * solver);

  double compute_base_dt(
    const TrackState & target, double * out_target_age = nullptr,
    double * out_delay_time = nullptr) const;
  bool solve_hit_dt(
    const TrackState & target, double base_dt, double & bullet_speed, double & hit_dt,
    double & target_dist, bool log_warn = true) const;

  ArmorTrajTable build_armor_traj_table(const TrackState & target, double hit_dt) const;
  KSkipYawRef build_kskip_yaw_ref(
    const ArmorTrajTable & table, int k, const KSkipAnchor & anchor, double ref_base) const;
  void solve_yaw_for_ref(
    const Eigen::Matrix<double, 1, HORIZON> & yaw_ref, Eigen::Matrix<double, 2, HORIZON> & x_out,
    Eigen::Matrix<double, 1, HORIZON - 1> & u_out, bool reset_work);
  KSkipEvalResult select_k_via_mpc(
    const ArmorTrajTable & table, const KSkipAnchor & anchor, double ref_base, double min_dist);
  KSkipEvalResult solve_kskip_yaw(
    const ArmorTrajTable & table, double vyaw_est, double ref_base, int closest_now,
    double target_dist);
  Eigen::Matrix<double, 2, HORIZON> build_pitch_ref(
    const ArmorTrajTable & table, const std::vector<int> & active_plates,
    const std::vector<bool> & in_hold, double bullet_speed) const;

  Eigen::Matrix<double, 2, 1> compute_aim(
    const TrackState & target, const Eigen::VectorXd & x, double bullet_speed,
    Eigen::Vector4d * out_xyza = nullptr, std::optional<int> plate_id = std::nullopt,
    double * out_dist = nullptr) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP
