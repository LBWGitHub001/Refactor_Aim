#include "methods/tracker/track_state.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <stdexcept>
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
/// 平移 CA 9 维 + yaw/w + 四板半径 + 三板高度差。
constexpr int STATE_DIM = 18;
/// 前哨站相邻档位板心高度差，单位 m。
constexpr double kOutpostLevelDu = 0.102;

/// x vx ax y vy ay z vz az yaw w r1 r2 r3 r4 h1 h2 h3
enum StateIndex : int
{
  S_X = 0,
  S_VX = 1,
  S_AX = 2,
  S_Y = 3,
  S_VY = 4,
  S_AY = 5,
  S_Z = 6,
  S_VZ = 7,
  S_AZ = 8,
  S_YAW = 9,
  S_W = 10,
  S_R1 = 11,
  S_R2 = 12,
  S_R3 = 13,
  S_R4 = 14,
  S_H1 = 15,
  S_H2 = 16,
  S_H3 = 17
};

int r_index(int id) { return S_R1 + id; }

/// 旧 11/14 维 p0 展开到 18 维，便于沿用尚未改写的配置。
Eigen::VectorXd expand_p0(const Eigen::VectorXd & p0)
{
  if (p0.size() == STATE_DIM) return p0;

  Eigen::VectorXd out(STATE_DIM);
  if (p0.size() == 14) {
    // 旧布局: x vx ax y vy ay z vz az a w r l h
    out << p0[0], p0[1], p0[2], p0[3], p0[4], p0[5], p0[6], p0[7], p0[8], p0[9], p0[10], p0[11],
      p0[11], p0[11], p0[11], p0[13], p0[13], p0[13];
  } else {
    // 更旧布局: x vx y vy z vz a w r l h
    out << p0[0], p0[1], 1.0, p0[2], p0[3], 1.0, p0[4], p0[5], 1.0, p0[6], p0[7], p0[8], p0[8],
      p0[8], p0[8], p0[10], p0[10], p0[10];
  }
  return out;
}
}  // namespace

TrackState::TrackState(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig, EkfParams ekf_params)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  update_count_(0),
  armor_num_(armor_num),
  t_(t),
  is_switch_(false),
  is_converged_(false),
  switch_count_(0),
  ekf_params_(ekf_params)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // 四块板半径初值相同；高度差从 0 起估。
  Eigen::VectorXd x0{
    {center_x, 0, 0, center_y, 0, 0, center_z, 0, 0, ypr[0], 0, r, r, r, r, 0, 0, 0}};
  Eigen::MatrixXd P0 = expand_p0(P0_dig).asDiagonal();

  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[S_YAW] = tools::limit_rad(c[S_YAW]);
    return c;
  };

  ekf_ = modules::math::ExtendedKalmanFilter(x0, P0, x_add);

  outpost_anchor_enabled_ = ekf_params.outpost_anchor_enabled;
  outpost_anchor_min_count_ = ekf_params.outpost_anchor_min_count;
  outpost_anchor_sigma_gate_ = ekf_params.outpost_anchor_sigma_gate;
}

TrackState::TrackState(double x, double vyaw, double radius, double h) : armor_num_(4)
{
  ekf_params_.q_xyz_acc_var = 100.0;
  ekf_params_.q_yaw_acc_var = 75.0;
  ekf_params_.r_yaw = 4.0e-2;
  ekf_params_.r_pitch = 4.0e-2;
  ekf_params_.r_dist_base = 1.5e-2;

  // 保持旧语义：0/2 号板高度为 z，1/3 号板为 z + h
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, 0, 0, 0, vyaw, radius, radius, radius, radius, h, 0, h}};
  Eigen::VectorXd P0_dig = Eigen::VectorXd::Zero(STATE_DIM);
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[S_YAW] = tools::limit_rad(c[S_YAW]);
    return c;
  };

  ekf_ = modules::math::ExtendedKalmanFilter(x0, P0, x_add);
}

void TrackState::predict(std::chrono::steady_clock::time_point t) { predict(t, std::nullopt); }

void TrackState::predict(
  std::chrono::steady_clock::time_point t, const std::optional<Eigen::Vector2d> & acc)
{
  predict_step(tools::delta_time(t, t_), acc);
  t_ = t;
}

void TrackState::predict(double dt) { predict_step(dt, std::nullopt); }

void TrackState::control(double dt, const Eigen::Vector2d & acc)
{
  Eigen::Matrix<double, STATE_DIM, 2> B = Eigen::Matrix<double, STATE_DIM, 2>::Zero();
  B(S_X, 0) = B(S_Y, 1) = 0.5 * dt * dt;
  B(S_VX, 0) = B(S_VY, 1) = dt;
  const Eigen::Vector2d variances(ekf_params_.m_ax, ekf_params_.m_ay);
  ekf_.control(B, acc, variances.asDiagonal());
}

void TrackState::predict_step(double dt, const std::optional<Eigen::Vector2d> & acc)
{
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(STATE_DIM, STATE_DIM);
  for (int k = 0; k < 3; k++) {
    const int p = 3 * k;
    const int v = p + 1;
    const int a = p + 2;
    F(p, v) = dt;
    F(p, a) = 0.5 * dt * dt;
    F(v, a) = dt;
  }
  F(S_YAW, S_W) = dt;

  const double v1 = ekf_params_.q_xyz_acc_var;
  const double v2 = ekf_params_.q_yaw_acc_var;
  const auto a = dt * dt * dt * dt / 4;
  const auto b = dt * dt * dt / 2;
  const auto c = dt * dt;

  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(STATE_DIM, STATE_DIM);
  const auto T2 = dt * dt;
  const auto T3 = T2 * dt;
  const auto T4 = T3 * dt;
  const auto T5 = T4 * dt;
  const auto q11 = v1 * T5 / 20;
  const auto q12 = v1 * T4 / 8;
  const auto q13 = v1 * T3 / 6;
  const auto q22 = v1 * T3 / 3;
  const auto q23 = v1 * T2 / 2;
  const auto q33 = v1 * dt;
  for (int k = 0; k < 3; k++) {
    const int p = 3 * k;
    const int v = p + 1;
    const int a_i = p + 2;
    Q(p, p) = q11;
    Q(p, v) = q12;
    Q(p, a_i) = q13;
    Q(v, p) = q12;
    Q(v, v) = q22;
    Q(v, a_i) = q23;
    Q(a_i, p) = q13;
    Q(a_i, v) = q23;
    Q(a_i, a_i) = q33;
  }
  Q(S_YAW, S_YAW) = a * v2;
  Q(S_YAW, S_W) = b * v2;
  Q(S_W, S_YAW) = b * v2;
  Q(S_W, S_W) = c * v2;

  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[S_YAW] = tools::limit_rad(x_prior[S_YAW]);
    return x_prior;
  };

  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[S_W]) > 2)
    this->ekf_.x[S_W] = this->ekf_.x[S_W] > 0 ? 2.51 : -2.51;

  const bool controlled = acc && acc->allFinite() && dt > 0 && ekf_params_.enable_ego_acc;
  if (controlled) {
    // 水平补偿接管 x/vx 与 y/vy 的过程噪声，z 轴仍走 CA。
    Q(S_X, S_X) = Q(S_X, S_VX) = Q(S_VX, S_X) = Q(S_VX, S_VX) = 0;
    Q(S_Y, S_Y) = Q(S_Y, S_VY) = Q(S_VY, S_Y) = Q(S_VY, S_VY) = 0;
  }
  ekf_.predict(F, Q, f);
  if (controlled) control(dt, *acc);
}

void TrackState::update(const Armor & armor, int id)
{
  if (id < 0 || id >= armor_num_) throw std::out_of_range("装甲板索引超出跟踪模型范围");
  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  update_ypda(armor, id);

  if (armor_num_ == 3 && name == ArmorName::outpost) update_outpost_level(armor, id);
}

void TrackState::update_ypda(const Armor & armor, int id)
{
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);

  const double cos_view = std::abs(std::cos(delta_angle));
  const double view_penalty = 1.0 / std::max(cos_view, 0.5);
  const double yaw_switch_penalty = is_switch_ ? ekf_params_.r_yaw_adaptive_factor : 1.0;

  const double obs_d = std::abs(armor.ypd_in_world[2]);
  double r_dist_var = 0.0;
  if (ekf_params_.r_dist_k > 0.0) {
    const double d2 = obs_d * obs_d;
    r_dist_var = std::max(ekf_params_.r_dist_k * d2 * d2, 1e-6) * view_penalty;
  } else {
    r_dist_var = (std::log(std::abs(delta_angle) + 1.0) + 1.0) * view_penalty;
  }

  Eigen::VectorXd R_dig{
    {ekf_params_.r_yaw * view_penalty, ekf_params_.r_pitch, r_dist_var,
     (std::log(obs_d + 1.0) / 200 + ekf_params_.r_dist_base) * yaw_switch_penalty}};
  Eigen::MatrixXd R = R_dig.asDiagonal();

  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[S_YAW] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};

  ekf_.update(z, H, R, h, z_subtract);
}

void TrackState::update_outpost_level(const Armor & armor, int id)
{
  if (!outpost_anchor_enabled_) return;

  const int slot = id;
  const double z_obs = armor.xyz_in_world[2];

  if (!outpost_anchor_locked_) {
    const int n = ++outpost_slot_count_[slot];
    const double delta = z_obs - outpost_slot_mean_[slot];
    outpost_slot_mean_[slot] += delta / static_cast<double>(n);
    outpost_slot_var_[slot] += delta * (z_obs - outpost_slot_mean_[slot]);
  }

  if (
    !outpost_anchor_locked_ && outpost_slot_count_[0] >= outpost_anchor_min_count_ &&
    outpost_slot_count_[1] >= outpost_anchor_min_count_ &&
    outpost_slot_count_[2] >= outpost_anchor_min_count_) {
    bool separable = true;
    for (int i = 0; i < 3 && separable; ++i) {
      for (int j = i + 1; j < 3; ++j) {
        const double var_i =
          outpost_slot_var_[i] / static_cast<double>(outpost_slot_count_[i] - 1);
        const double var_j =
          outpost_slot_var_[j] / static_cast<double>(outpost_slot_count_[j] - 1);
        const double se = std::sqrt(
          var_i / static_cast<double>(outpost_slot_count_[i]) +
          var_j / static_cast<double>(outpost_slot_count_[j]));
        if (std::abs(outpost_slot_mean_[i] - outpost_slot_mean_[j]) <=
            outpost_anchor_sigma_gate_ * se) {
          separable = false;
        }
      }
    }

    if (separable) {
      int idx[3] = {0, 1, 2};
      std::sort(idx, idx + 3, [&](int a, int b) {
        return outpost_slot_mean_[a] < outpost_slot_mean_[b];
      });
      outpost_lvl_slot_[idx[0]] = 0;
      outpost_lvl_slot_[idx[1]] = 1;
      outpost_lvl_slot_[idx[2]] = 2;

      // 锁定后把中档高度写入 S_Z，并清掉锁定前按错档拟合的 vz/az。
      ekf_.x[S_Z] = outpost_slot_mean_[idx[1]];
      ekf_.x[S_VZ] = 0.0;
      ekf_.x[S_AZ] = 0.0;
      ekf_.P(S_Z, S_VZ) = 0.0;
      ekf_.P(S_VZ, S_Z) = 0.0;
      ekf_.P(S_Z, S_AZ) = 0.0;
      ekf_.P(S_AZ, S_Z) = 0.0;
      ekf_.P(S_VZ, S_AZ) = 0.0;
      ekf_.P(S_AZ, S_VZ) = 0.0;
      outpost_anchor_locked_ = true;
    }
  }
}

void TrackState::set_outpost_anchor_params(bool enabled, int min_count, double sigma_gate)
{
  outpost_anchor_enabled_ = enabled;
  outpost_anchor_min_count_ = min_count;
  outpost_anchor_sigma_gate_ = sigma_gate;
}

Eigen::VectorXd TrackState::ekf_x() const { return ekf_.x; }

const modules::math::ExtendedKalmanFilter & TrackState::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> TrackState::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[S_YAW] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return armor_xyza_list;
}

bool TrackState::diverged() const
{
  bool r_ok = true;
  for (int i = 0; i < armor_num_; ++i) {
    const auto r = ekf_.x[r_index(i)];
    r_ok = r_ok && (r > 0.05 && r < 0.5);
  }

  if (r_ok) return false;

#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::log(
    "DEBUG", "[Tracker] r=[{:.3f},{:.3f},{:.3f},{:.3f}], h=[{:.3f},{:.3f},{:.3f}]", ekf_.x[S_R1],
    ekf_.x[S_R2], ekf_.x[S_R3], ekf_.x[S_R4], ekf_.x[S_H1], ekf_.x[S_H2], ekf_.x[S_H3]);
#endif
  return true;
}

bool TrackState::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

Eigen::Vector3d TrackState::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[S_YAW] + id * 2 * CV_PI / armor_num_);
  const auto r = x[r_index(id)];
  const auto armor_x = x[S_X] - r * std::cos(angle);
  const auto armor_y = x[S_Y] - r * std::sin(angle);

  const bool use_level = (armor_num_ == 3) && (name == ArmorName::outpost);
  if (use_level) {
    // 锁定前按 (id+1)%3 静态映射，首帧可见板记为中档。
    const int level = outpost_anchor_locked_ ? outpost_lvl_slot_[id] : ((id + 1) % 3);
    const auto armor_z = x[S_Z] + (level - 1) * kOutpostLevelDu;
    return {armor_x, armor_y, armor_z};
  }

  const auto armor_z = x[S_Z] + (id == 0 ? 0.0 : x[S_H1 + id - 1]);
  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd TrackState::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[S_YAW] + id * 2 * CV_PI / armor_num_);
  const auto r = x[r_index(id)];
  const auto dx_da = r * std::sin(angle);
  const auto dy_da = -r * std::cos(angle);
  const auto dx_dr = -std::cos(angle);
  const auto dy_dr = -std::sin(angle);

  Eigen::MatrixXd H_armor_xyza = Eigen::MatrixXd::Zero(4, STATE_DIM);
  H_armor_xyza(0, S_X) = 1;
  H_armor_xyza(0, S_YAW) = dx_da;
  H_armor_xyza(0, r_index(id)) = dx_dr;
  H_armor_xyza(1, S_Y) = 1;
  H_armor_xyza(1, S_YAW) = dy_da;
  H_armor_xyza(1, r_index(id)) = dy_dr;
  H_armor_xyza(2, S_Z) = 1;
  const bool use_level = (armor_num_ == 3) && (name == ArmorName::outpost);
  if (!use_level && id != 0) H_armor_xyza(2, S_H1 + id - 1) = 1;
  H_armor_xyza(3, S_YAW) = 1;

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool TrackState::checkinit() { return isinit; }

}  // namespace auto_aim
