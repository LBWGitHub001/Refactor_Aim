#include "methods/tracker/track_state.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

#include "tools/checks.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
constexpr int kStateDimCv = CvCaImm::kCvDim;  // 15
constexpr double kOutpostLevelDu = 0.102;
constexpr int kAnchorMinCountDefault = 5;
constexpr double kAnchorSigmaGateDefault = 3.0;
constexpr double kRadiusClampMin = 0.12;
constexpr double kRadiusClampMax = 0.45;
constexpr double kHeightClampAbs = 0.25;

// 15/18 维 IMM 状态索引
enum StateIndex : int
{
  S_X = 0,
  S_VX = 1,
  S_Y = 2,
  S_VY = 3,
  S_Z = 4,
  S_VZ = 5,
  S_YAW = 6,
  S_W = 7,
  S_R0 = 8,
  S_R1 = 9,
  S_R2 = 10,
  S_R3 = 11,
  S_H1 = 12,
  S_H2 = 13,
  S_H3 = 14,
  S_AX = 15,
  S_AY = 16,
  S_AZ = 17
};

Eigen::VectorXd expand_p0_15(const Eigen::VectorXd & p0)
{
  if (p0.size() == kStateDimCv) return p0;

  Eigen::VectorXd out(kStateDimCv);
  if (p0.size() == CvCaImm::kCaDim) {
    // 兼容旧 Refactor_Aim 18 维 [x vx ax y vy ay z vz az yaw w r1..4 h1..3]
    out << p0[0], p0[1], p0[3], p0[4], p0[6], p0[7], p0[9], p0[10], p0[11], p0[12], p0[13], p0[14],
      p0[15], p0[16], p0[17];
    return out;
  }
  if (p0.size() == 14) {
    // 兼容旧 14 维 [x vx ax y vy ay z vz az a w r l h]
    out << p0[0], p0[1], p0[3], p0[4], p0[6], p0[7], p0[9], p0[10], p0[11], p0[11], p0[11], p0[11],
      p0[13], p0[13], p0[13];
    return out;
  }
  if (p0.size() == 11) {
    // 兼容旧 11 维 [x vx y vy z vz yaw w r l h]
    out.head(8) = p0.head(8);
    if (p0[9] <= 0.0) {
      out[S_R0] = p0[8];
      out[S_R1] = p0[8];
      out[S_R2] = p0[8];
      out[S_R3] = p0[8];
      out[S_H1] = p0[10];
      out[S_H2] = p0[10];
      out[S_H3] = p0[10];
    } else {
      const double pr = std::min(std::max(p0[8], p0[9]), 0.004);
      const double ph = std::min(p0[10], 0.010);
      out[S_R0] = pr;
      out[S_R1] = pr;
      out[S_R2] = pr;
      out[S_R3] = pr;
      out[S_H1] = ph;
      out[S_H2] = ph;
      out[S_H3] = ph;
    }
    return out;
  }

  out << 0.25, 16, 0.25, 16, 0.25, 16, 0.4, 100, 0.004, 0.004, 0.004, 0.004, 0.010, 0.010, 0.010;
  return out;
}
}  // namespace

TrackState::TrackState(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig, EkfParams ekf_params)
: name(armor.name),
  armor_type(armor.type),
  priority(armor.priority),
  jumped(false),
  last_id(0),
  armor_num_(armor_num),
  switch_count_(0),
  update_count_(0),
  is_switch_(false),
  is_converged_(false),
  t_(t),
  ekf_params_(ekf_params)
{
  const double r = radius;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  const double center_x = xyz[0] + r * std::cos(ypr[0]);
  const double center_y = xyz[1] + r * std::sin(ypr[0]);
  const double center_z = xyz[2];

  Eigen::VectorXd x0(kStateDimCv);
  x0 << center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, r, r, r, 0, 0, 0;
  const Eigen::VectorXd p0_15 = expand_p0_15(P0_dig);
  const Eigen::MatrixXd P0 = p0_15.asDiagonal();

  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[S_YAW] = tools::limit_rad(c[S_YAW]);
    return c;
  };

  ekf_ = modules::math::ExtendedKalmanFilter(x0, P0, x_add);
  imm_enabled_ = ekf_params_.imm_enabled;
  if (imm_enabled_) {
    imm_.init(
      x0, p0_15, ekf_params_.imm_p0_accel, ekf_params_.imm_pi_cv, ekf_params_.imm_pi_ca,
      ekf_params_.imm_mu_cv, ekf_params_.imm_ca_tau, ekf_params_.imm_huber_k,
      ekf_params_.imm_accel_retention, ekf_params_.imm_ca_tau_pred);
    publish_imm(nullptr);
  }

  outpost_anchor_enabled_ = ekf_params_.outpost_anchor_enabled;
  outpost_anchor_min_count_ = std::max(2, ekf_params_.outpost_anchor_min_count);
  outpost_anchor_sigma_gate_ =
    (std::isfinite(ekf_params_.outpost_anchor_sigma_gate) &&
     ekf_params_.outpost_anchor_sigma_gate > 0.0)
      ? ekf_params_.outpost_anchor_sigma_gate
      : kAnchorSigmaGateDefault;

  if (armor_num == 3 && name == ArmorName::outpost) {
    outpost_anchor_locked_ = false;
    outpost_lvl_slot_ = {{0, 1, 2}};
    outpost_slot_count_ = {{0, 0, 0}};
    outpost_slot_mean_ = {{0.0, 0.0, 0.0}};
    outpost_slot_var_ = {{0.0, 0.0, 0.0}};
    outpost_last_obs_id_ = -1;
    outpost_last_e_z_ = 0.0;
  }
}

TrackState::TrackState(double x, double vyaw, double radius, double h)
: armor_num_(4), t_(std::chrono::steady_clock::now())
{
  Eigen::VectorXd x0(kStateDimCv);
  x0 << x, 0, 0, 0, 0, 0, 0, vyaw, radius, radius, radius, radius, h, 0, h;
  Eigen::VectorXd P0_dig = Eigen::VectorXd::Zero(kStateDimCv);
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
  const double dt = tools::delta_time(t, t_);
  predict_step(dt, acc);
  t_ = t;
}

void TrackState::predict(double dt) { predict_step(dt, std::nullopt); }

void TrackState::predict_step(double dt, const std::optional<Eigen::Vector2d> & acc)
{
  last_matched_ids_.clear();
  if (!SP_CHECK_FINITE(dt, "predict: dt")) return;

  if (dt > 1e-6) missed_frames_++;

  // 前哨站转速特判
  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[S_W]) > 2) {
    this->ekf_.x[S_W] = this->ekf_.x[S_W] > 0 ? 2.51 : -2.51;
    if (imm_enabled_) imm_.set_yaw_rate(this->ekf_.x[S_W]);
  }

  const bool controlled =
    acc.has_value() && acc->allFinite() && dt > 0.0 && ekf_params_.enable_ego_acc;
  const std::optional<Eigen::Vector2d> eff_acc = controlled ? acc : std::nullopt;

  if (imm_enabled_) {
    const double q_xyz =
      ekf_params_.imm_q_xyz > 0.0 ? ekf_params_.imm_q_xyz : ekf_params_.q_xyz_acc_var;
    imm_.predict(
      dt, q_xyz, ekf_params_.q_yaw_acc_var, ekf_params_.imm_q_jerk, ekf_params_.imm_q_yaw_ca,
      eff_acc, ekf_params_.m_ax, ekf_params_.m_ay);
    publish_imm(nullptr);
    return;
  }

  // 15 维 CV 单模型回退
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kStateDimCv, kStateDimCv);
  F(S_X, S_VX) = dt;
  F(S_Y, S_VY) = dt;
  F(S_Z, S_VZ) = dt;
  F(S_YAW, S_W) = dt;

  const double v1 = ekf_params_.q_xyz_acc_var;
  const double v2 = ekf_params_.q_yaw_acc_var;
  const double a = dt * dt * dt * dt / 4;
  const double b = dt * dt * dt / 2;
  const double c = dt * dt;
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(kStateDimCv, kStateDimCv);
  for (int k : {0, 2, 4}) {
    Q(k, k) = a * v1;
    Q(k, k + 1) = Q(k + 1, k) = b * v1;
    Q(k + 1, k + 1) = c * v1;
  }
  Q(S_YAW, S_YAW) = a * v2;
  Q(S_YAW, S_W) = Q(S_W, S_YAW) = b * v2;
  Q(S_W, S_W) = c * v2;

  if (controlled) {
    Q.topLeftCorner(4, 4).setZero();
  }

  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[S_YAW] = tools::limit_rad(x_prior[S_YAW]);
    return x_prior;
  };

  ekf_.predict(F, Q, f);
  if (controlled) {
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(kStateDimCv, 2);
    B(S_X, 0) = B(S_Y, 1) = 0.5 * dt * dt;
    B(S_VX, 0) = B(S_VY, 1) = dt;
    const Eigen::Vector2d variances(ekf_params_.m_ax, ekf_params_.m_ay);
    ekf_.control(B, *eff_acc, variances.asDiagonal());
  }
}

Eigen::VectorXd TrackState::state_at(double dt) const
{
  if (imm_enabled_) return imm_.state_at(dt);

  Eigen::VectorXd x = ekf_.x;
  if (x.size() < kStateDimCv) return x;
  CvCaImm::extrapolate(x, dt, false);
  return x;
}

std::pair<double, double> TrackState::bearing_noise_var() const
{
  const double ky = ekf_params_.blur_ang_k * gimbal_omega_yaw_;
  const double kp = ekf_params_.blur_ang_k * gimbal_omega_pitch_;
  const double r_yaw = ekf_params_.r_yaw + ky * ky + 0.0625 * kp * kp;
  const double r_pitch = ekf_params_.r_pitch + kp * kp + 0.0625 * ky * ky;
  return {r_yaw, r_pitch};
}

std::pair<double, double> TrackState::depth_noise_terms(double dist, double angle_err) const
{
  const double d = std::max(0.2, dist);
  const double cos_a = std::max(0.25, std::cos(std::abs(angle_err)));
  const double oblique_dist = std::clamp(1.0 / (cos_a * cos_a * cos_a * cos_a), 1.0, 25.0);
  const double dist_scale = std::max(1.0, (d / 1.5) * (d / 1.5));
  double target_spin_rate = 0.0;
  const int n_r = std::min(armor_num_, 4);
  if (n_r > 0 && ekf_.x.size() >= S_R0 + n_r) {
    double r_sum = 0.0;
    for (int i = 0; i < n_r; ++i) r_sum += ekf_.x[S_R0 + i];
    const double r_avg =
      std::clamp(r_sum / static_cast<double>(n_r), kRadiusClampMin, kRadiusClampMax);
    target_spin_rate = std::abs(ekf_.x[S_W]) * r_avg / d;
  }
  const double eff_yaw_rate = std::hypot(gimbal_omega_yaw_, target_spin_rate);
  const double blur_rate =
    std::hypot(gimbal_omega_pitch_, ekf_params_.blur_dist_yaw_ratio * eff_yaw_rate);
  const double blur_d =
    ekf_params_.blur_dist_k * d * d * ekf_params_.blur_exposure_s * blur_rate;
  const double r_dist = ekf_params_.r_dist_base * dist_scale * oblique_dist + blur_d * blur_d;
  return {r_dist, blur_d};
}

double TrackState::bearing_nis_ca(const Armor & armor, int id) const
{
  const auto & filt = imm_enabled_ ? imm_.ca() : ekf_;
  if (filt.x.size() < kStateDimCv || filt.P.rows() < kStateDimCv || filt.P.cols() < kStateDimCv) {
    return 0.0;
  }
  const Eigen::Vector3d xyz_p = h_armor_xyz(filt.x, id);
  const Eigen::Vector3d ypd_p = tools::xyz2ypd(xyz_p);
  const Eigen::Vector2d r2(
    tools::limit_rad(armor.ypd_in_world[0] - ypd_p[0]),
    tools::limit_rad(armor.ypd_in_world[1] - ypd_p[1]));
  const Eigen::MatrixXd H2 = h_jacobian(filt.x, id).topRows(2);
  const auto [r_y, r_p] = bearing_noise_var();
  const double d_p = std::max(0.5, ypd_p[2]);
  const double floor_var = (0.025 / d_p) * (0.025 / d_p);
  Eigen::Matrix2d S2 = H2 * filt.P * H2.transpose();
  S2(0, 0) += std::max(r_y, floor_var);
  S2(1, 1) += std::max(r_p, floor_var);
  const double det = S2(0, 0) * S2(1, 1) - S2(0, 1) * S2(1, 0);
  if (!std::isfinite(det) || det <= 1e-18) return 1e9;
  const double inv_det = 1.0 / det;
  Eigen::Matrix2d S2_inv;
  S2_inv(0, 0) = S2(1, 1) * inv_det;
  S2_inv(0, 1) = -S2(0, 1) * inv_det;
  S2_inv(1, 0) = -S2(1, 0) * inv_det;
  S2_inv(1, 1) = S2(0, 0) * inv_det;
  return r2.dot(S2_inv * r2);
}

std::vector<TrackState::MatchedArmor> TrackState::match_armors(
  const std::vector<const Armor *> & valid_armors, bool is_fallback, bool converged) const
{
  const std::vector<Eigen::Vector4d> xyza_list = armor_xyza_list();
  const double center_azim = std::atan2(ekf_.x[S_Y], ekf_.x[S_X]);
  const double d_ref = std::max(0.5, std::hypot(ekf_.x[S_X], ekf_.x[S_Y], ekf_.x[S_Z]));

  std::array<Eigen::Vector3d, 4> ypd_pred;
  std::array<double, 4> facing_err{};
  std::array<double, 4> facing_pen{};
  std::array<double, 4> sigma_d{};
  const double facing_hard_gate = converged ? 1.60 : 2.20;
  for (int id = 0; id < armor_num_; ++id) {
    ypd_pred[id] = tools::xyz2ypd(xyza_list[id].head<3>());
    facing_err[id] = std::abs(tools::limit_rad(xyza_list[id][3] - center_azim));
    facing_pen[id] =
      (converged && facing_err[id] > 1.35) ? (2.0 * (facing_err[id] - 1.35)) : 0.0;
    sigma_d[id] = std::sqrt(depth_noise_terms(ypd_pred[id][2], facing_err[id]).first);
  }

  const int miss = std::max(0, missed_frames_ - 1);

  const size_t M = valid_armors.size();
  std::vector<std::array<double, 4>> cost_mat(M);
  std::vector<std::array<bool, 4>> valid_mat(M);
  std::vector<double> min_cost(M, 1e18);
  std::vector<size_t> survivors;
  survivors.reserve(M);

  for (size_t m = 0; m < M; ++m) {
    const Armor & a = *valid_armors[m];
    valid_mat[m].fill(false);
    cost_mat[m].fill(1e18);
    bool any_ok = false;

    for (int id = 0; id < armor_num_; ++id) {
      if (facing_err[id] > facing_hard_gate) continue;

      const double delta_bearing = std::hypot(
        tools::limit_rad(a.ypd_in_world[0] - ypd_pred[id][0]),
        tools::limit_rad(a.ypd_in_world[1] - ypd_pred[id][1]));
      const double lat = ypd_pred[id][2] * delta_bearing;
      const double derr = std::abs(a.ypd_in_world[2] - ypd_pred[id][2]);
      const double yaw_err = std::abs(tools::limit_rad(a.ypr_in_world[0] - xyza_list[id][3]));

      double dist_hard = 0.90;
      if (!converged) {
        dist_hard = std::min(1.60, std::max(0.90, 3.0 * std::hypot(0.35, sigma_d[id])));
      } else if (!is_fallback) {
        dist_hard =
          std::min(2.20, std::max(std::min(1.50, 0.85 + 0.03 * miss), 3.5 * sigma_d[id]));
      } else {
        dist_hard =
          std::min(1.80, std::max(std::min(0.95, 0.55 + 0.025 * miss), 3.0 * sigma_d[id]));
      }
      if (derr > dist_hard) continue;

      if (!converged) {
        const double lat_hard = is_fallback ? 0.55 : 0.80;
        if (lat > lat_hard) continue;
      } else if (!is_fallback) {
        const double lat_hard = std::min(0.55, 0.40 + 0.015 * miss);
        const double lat_yaw_mid = std::min(0.28, 0.18 + 0.01 * miss);
        if (lat > lat_hard || (lat > lat_yaw_mid && yaw_err > 1.25)) continue;
      } else {
        const double lat_hard = std::min(0.45, 0.22 + 0.015 * miss);
        if (lat > lat_hard) continue;
        if (lat >= 0.08 && yaw_err >= 1.15) continue;
        const double nis2 = bearing_nis_ca(a, id);
        if (nis2 > 13.82 || (lat > 0.08 && nis2 > 9.21)) continue;
      }

      const double lat_cost =
        (lat <= 0.16) ? (lat / 0.08) : (2.0 + 2.0 * std::log1p((lat - 0.16) / 0.16));
      const double yaw_cost =
        (yaw_err <= 1.10) ? (0.5 * yaw_err) : (0.55 + 1.8 * (yaw_err - 1.10));
      const double total_cost = lat_cost + yaw_cost + facing_pen[id];

      cost_mat[m][id] = total_cost;
      valid_mat[m][id] = true;
      any_ok = true;
      if (total_cost < min_cost[m]) min_cost[m] = total_cost;
    }

    if (any_ok) survivors.push_back(m);
  }

  if (survivors.empty()) return {};

  std::sort(survivors.begin(), survivors.end(), [&](size_t a, size_t b) {
    if (std::abs(min_cost[a] - min_cost[b]) > 1e-9) return min_cost[a] < min_cost[b];
    return valid_armors[a]->confidence > valid_armors[b]->confidence;
  });

  std::vector<size_t> kept;
  kept.reserve(survivors.size());
  for (size_t m : survivors) {
    const Armor & am = *valid_armors[m];
    bool is_dup = false;
    for (size_t k : kept) {
      const Armor & ak = *valid_armors[k];
      const double db = std::hypot(
        tools::limit_rad(am.ypd_in_world[0] - ak.ypd_in_world[0]),
        tools::limit_rad(am.ypd_in_world[1] - ak.ypd_in_world[1]));
      if (d_ref * db < 0.09) {
        is_dup = true;
        break;
      }
    }
    if (!is_dup) kept.push_back(m);
  }

  struct Assignment
  {
    size_t m = 0;
    int id = -1;
    double cost = 1e18;
  };
  std::vector<Assignment> selected;

  auto pick_best_single = [&]() {
    bool found = false;
    Assignment best;
    for (size_t m : kept) {
      for (int id = 0; id < armor_num_; ++id) {
        if (!valid_mat[m][id]) continue;
        if (!found || cost_mat[m][id] < best.cost) {
          best = {m, id, cost_mat[m][id]};
          found = true;
        }
      }
    }
    if (found) selected.push_back(best);
  };

  if (kept.size() == 1) {
    pick_best_single();
  } else {
    bool found_pair = false;
    double best_pair_cost = 1e18;
    Assignment best_l;
    Assignment best_r;

    for (size_t i = 0; i < kept.size(); ++i) {
      for (size_t j = i + 1; j < kept.size(); ++j) {
        const size_t mi = kept[i];
        const size_t mj = kept[j];
        const Armor & ai = *valid_armors[mi];
        const Armor & aj = *valid_armors[mj];
        const double d_az = tools::limit_rad(ai.ypd_in_world[0] - aj.ypd_in_world[0]);
        if (std::abs(d_az) < 1e-4) continue;

        const double chord = d_ref * std::abs(d_az);
        if (chord < 0.09 || chord > 2.2 * kRadiusClampMax + 0.15) continue;
        if (d_ref * std::abs(tools::limit_rad(ai.ypd_in_world[1] - aj.ypd_in_world[1])) > 0.35) {
          continue;
        }

        const size_t m_left = (d_az > 0.0) ? mi : mj;
        const size_t m_right = (d_az > 0.0) ? mj : mi;
        const double dd_pair = std::abs(
          valid_armors[m_left]->ypd_in_world[2] - valid_armors[m_right]->ypd_in_world[2]);
        for (int id_right = 0; id_right < armor_num_; ++id_right) {
          const int id_left = (id_right - 1 + armor_num_) % armor_num_;
          if (!valid_mat[m_left][id_left] || !valid_mat[m_right][id_right]) continue;
          const double max_dd =
            std::min(2.5, 1.2 + 2.0 * std::max(sigma_d[id_left], sigma_d[id_right]));
          if (dd_pair > max_dd) continue;

          const double pair_cost = cost_mat[m_left][id_left] + cost_mat[m_right][id_right];
          if (!found_pair || pair_cost < best_pair_cost) {
            found_pair = true;
            best_pair_cost = pair_cost;
            best_l = {m_left, id_left, cost_mat[m_left][id_left]};
            best_r = {m_right, id_right, cost_mat[m_right][id_right]};
          }
        }
      }
    }

    if (found_pair) {
      const bool left_first =
        (std::abs(facing_err[best_l.id] - facing_err[best_r.id]) > 1e-6)
          ? (facing_err[best_l.id] < facing_err[best_r.id])
          : (best_l.cost <= best_r.cost);
      if (left_first) {
        selected.push_back(best_l);
        selected.push_back(best_r);
      } else {
        selected.push_back(best_r);
        selected.push_back(best_l);
      }
    } else {
      pick_best_single();
    }
  }

  std::vector<MatchedArmor> out;
  out.reserve(selected.size());
  for (const auto & s : selected) {
    if (!SP_CHECK(s.id >= 0 && s.id < armor_num_)) continue;
    out.push_back({valid_armors[s.m], s.id, s.cost});
  }
  return out;
}

bool TrackState::update(const Armor & armor)
{
  return update(std::vector<const Armor *>{&armor}, false, nullptr);
}

void TrackState::update(const Armor & armor, int id)
{
  if (id < 0 || id >= armor_num_) throw std::out_of_range("装甲板索引超出跟踪模型范围");
  if (id != 0) jumped = true;
  is_switch_ = (id != last_id);
  if (is_switch_) switch_count_++;
  last_id = id;
  update_count_++;
  missed_frames_ = 0;
  apply_armor_update(armor, id);
}

bool TrackState::update(
  const std::vector<const Armor *> & armors, bool is_fallback,
  std::vector<MatchedArmor> * matched_out)
{
  last_matched_ids_.clear();
  if (matched_out != nullptr) matched_out->clear();
  if (armors.empty()) return false;
  if (!SP_CHECK(armor_num_ == 3 || armor_num_ == 4)) return false;

  std::vector<const Armor *> valid_armors;
  valid_armors.reserve(armors.size());
  for (const Armor * ptr : armors) {
    if (ptr == nullptr) continue;
    if (
      !SP_CHECK_FINITE(ptr->xyz_in_world[0], "update: armor.xyz_in_world[0]") ||
      !SP_CHECK_FINITE(ptr->xyz_in_world[1], "update: armor.xyz_in_world[1]") ||
      !SP_CHECK_FINITE(ptr->xyz_in_world[2], "update: armor.xyz_in_world[2]") ||
      !SP_CHECK_FINITE(ptr->ypd_in_world[0], "update: armor.ypd_in_world[0]") ||
      !SP_CHECK_FINITE(ptr->ypd_in_world[1], "update: armor.ypd_in_world[1]") ||
      !SP_CHECK_FINITE(ptr->ypd_in_world[2], "update: armor.ypd_in_world[2]") ||
      !SP_CHECK_FINITE(ptr->ypr_in_world[0], "update: armor.ypr_in_world[0]")) {
      continue;
    }
    if (ptr->ypd_in_world[2] <= 0.05) continue;
    valid_armors.push_back(ptr);
  }
  if (valid_armors.empty()) return false;

  const auto selected = match_armors(valid_armors, is_fallback, convergened());
  if (selected.empty()) return false;

  for (const auto & s : selected) {
    if (s.id != 0) jumped = true;
    apply_armor_update(*s.armor, s.id);
    if (matched_out != nullptr) matched_out->push_back(s);
    last_matched_ids_.push_back(s.id);
  }

  const int primary_id = selected.front().id;
  const bool seen_prev =
    std::find(prev_matched_ids_.begin(), prev_matched_ids_.end(), primary_id) !=
    prev_matched_ids_.end();
  is_switch_ = (update_count_ > 0) && !seen_prev;
  if (is_switch_) switch_count_++;
  last_id = primary_id;
  update_count_++;
  missed_frames_ = 0;
  prev_matched_ids_ = last_matched_ids_;
  return true;
}

void TrackState::apply_armor_update(const Armor & armor, int id)
{
  update_ypda(armor, id);
  if (armor_num_ == 3 && name == ArmorName::outpost) {
    update_outpost_level(armor, id);
  }
}

void TrackState::set_gimbal_omega(double omega_yaw, double omega_pitch)
{
  gimbal_omega_yaw_ = std::abs(omega_yaw);
  gimbal_omega_pitch_ = std::abs(omega_pitch);
}

void TrackState::update_ypda(const Armor & armor, int id)
{
  const double center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  const double delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);
  const double dist = std::max(0.2, armor.ypd_in_world[2]);
  const double cos_a = std::max(0.25, std::cos(std::abs(delta_angle)));
  const double oblique_ang = std::clamp(1.0 / (cos_a * cos_a), 1.0, 6.0);
  const auto [r_dist, blur_d] = depth_noise_terms(dist, delta_angle);
  const auto [r_yaw, r_pitch] = bearing_noise_var();

  const double rel_blur = blur_d / dist;
  const double r_angle =
    (ekf_params_.r_angle_base + std::log(dist + 1.0) / 200.0) * oblique_ang +
    std::min(4.0, 2.0 * rel_blur * rel_blur);

  Eigen::VectorXd R_dig{{r_yaw, r_pitch, r_dist, r_angle}};
  Eigen::MatrixXd R = R_dig.asDiagonal();

  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    const Eigen::VectorXd xyz = h_armor_xyz(x, id);
    const Eigen::VectorXd ypd_x = tools::xyz2ypd(xyz);
    const double angle = tools::limit_rad(x[S_YAW] + id * 2 * CV_PI / armor_num_);
    return {ypd_x[0], ypd_x[1], ypd_x[2], angle};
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

  if (imm_enabled_) {
    auto H_of = [&](const Eigen::VectorXd & x) {
      Eigen::MatrixXd Hj = h_jacobian(x, id);
      if (Hj.cols() == x.size()) return Hj;
      Eigen::MatrixXd wide = Eigen::MatrixXd::Zero(Hj.rows(), x.size());
      wide.leftCols(Hj.cols()) = Hj;
      return wide;
    };
    auto clamp_fn = [this](Eigen::VectorXd & xv) { clamp_geometry(xv); };
    Eigen::MatrixXd R_lik;
    Eigen::MatrixXd * R_lik_ptr = nullptr;
    if (ekf_params_.imm_use_lik_r) {
      Eigen::VectorXd R_lik_dig(4);
      R_lik_dig << 1.0e-4, 1.0e-4, 4.0e-4, 1.0e-4;
      R_lik = R_lik_dig.asDiagonal();
      R_lik_ptr = &R_lik;
    }
    imm_.update(z, R, H_of, h, z_subtract, R_lik_ptr, clamp_fn);
    publish_imm(&imm_.dominant());
    return;
  }

  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  ekf_.update(z, H, R, h, z_subtract);
  clamp_geometry(ekf_.x);
}

void TrackState::clamp_geometry(Eigen::VectorXd & x) const
{
  if (x.size() < kStateDimCv) return;
  const int n_r = std::clamp(armor_num_, 0, 4);
  for (int i = 0; i < n_r; ++i) {
    x[S_R0 + i] = std::clamp(x[S_R0 + i], kRadiusClampMin, kRadiusClampMax);
  }
  const bool is_outpost_3 = (armor_num_ == 3 && name == ArmorName::outpost);
  if (!is_outpost_3) {
    for (int k = 0; k < 3; ++k) {
      x[S_H1 + k] = std::clamp(x[S_H1 + k], -kHeightClampAbs, kHeightClampAbs);
    }
  }
}

void TrackState::update_outpost_level(const Armor & armor, int id)
{
  if (!outpost_anchor_enabled_) return;
  if (!SP_CHECK(armor_num_ == 3)) return;
  if (!SP_CHECK(name == ArmorName::outpost)) return;
  if (!SP_CHECK(id >= 0 && id < 3)) return;
  if (!SP_CHECK_FINITE(armor.xyz_in_world[2], "outpost: z_obs")) return;

  const int slot = ((id % 3) + 3) % 3;
  const double z_obs = armor.xyz_in_world[2];

  outpost_last_obs_id_ = id;
  if (outpost_anchor_locked_) {
    const int level = outpost_lvl_slot_[slot];
    outpost_last_e_z_ = z_obs - (ekf_.x[S_Z] + (level - 1) * kOutpostLevelDu);
  } else {
    outpost_last_e_z_ = 0.0;
  }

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

      const bool perm = outpost_lvl_slot_[0] + outpost_lvl_slot_[1] + outpost_lvl_slot_[2] == 3 &&
                        outpost_lvl_slot_[0] != outpost_lvl_slot_[1] &&
                        outpost_lvl_slot_[1] != outpost_lvl_slot_[2] &&
                        outpost_lvl_slot_[0] != outpost_lvl_slot_[2];
      if (!SP_CHECK(perm)) return;

      const double z_mid = outpost_slot_mean_[idx[1]];
      if (!SP_CHECK_FINITE(z_mid, "outpost: z_mid before lock")) return;

      if (imm_enabled_) {
        imm_.reset_z_state(z_mid);
        publish_imm(nullptr);
      } else {
        ekf_.x[S_Z] = z_mid;
        ekf_.x[S_VZ] = 0.0;
        ekf_.P(S_Z, S_VZ) = 0.0;
        ekf_.P(S_VZ, S_Z) = 0.0;
      }
      outpost_anchor_locked_ = true;

      SP_CHECK_FINITE(ekf_.x[S_Z], "outpost: x[S_Z] after lock");

#ifdef AUTO_AIM_WITH_OMNISCOPE
      const double gap_lo = outpost_slot_mean_[idx[1]] - outpost_slot_mean_[idx[0]];
      const double gap_hi = outpost_slot_mean_[idx[2]] - outpost_slot_mean_[idx[1]];
      omniscope::log(
        "INFO",
        "[Outpost] anchor locked: count=[{},{},{}] mean=[{:.4f},{:.4f},{:.4f}] "
        "gap=[{:.1f},{:.1f}] mm (du={:.1f}) lvl=[{},{},{}]",
        outpost_slot_count_[0], outpost_slot_count_[1], outpost_slot_count_[2],
        outpost_slot_mean_[0], outpost_slot_mean_[1], outpost_slot_mean_[2], gap_lo * 1000.0,
        gap_hi * 1000.0, kOutpostLevelDu * 1000.0, outpost_lvl_slot_[0], outpost_lvl_slot_[1],
        outpost_lvl_slot_[2]);
#endif
    }
  }
}

void TrackState::publish_imm(const modules::math::ExtendedKalmanFilter * diagnostics)
{
  ekf_.x = imm_.x();
  ekf_.P = imm_.P();
  if (diagnostics == nullptr) return;
  ekf_.data = diagnostics->data;
  ekf_.last_nis = diagnostics->last_nis;
  ekf_.last_log_likelihood = diagnostics->last_log_likelihood;
  ekf_.recent_nis_failures = diagnostics->recent_nis_failures;
  ekf_.window_size = diagnostics->window_size;
}

Eigen::VectorXd TrackState::ekf_x() const { return ekf_.x; }

const modules::math::ExtendedKalmanFilter & TrackState::ekf() const { return ekf_; }

std::vector<Eigen::Vector4d> TrackState::armor_xyza_list() const { return armor_xyza(ekf_.x); }

std::vector<Eigen::Vector4d> TrackState::armor_xyza(const Eigen::VectorXd & x) const
{
  std::vector<Eigen::Vector4d> xyza_list;
  for (int i = 0; i < armor_num_; i++) {
    const double angle = tools::limit_rad(x[S_YAW] + i * 2 * CV_PI / armor_num_);
    const Eigen::Vector3d xyz = h_armor_xyz(x, i);
    xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return xyza_list;
}

bool TrackState::diverged() const
{
  if (ekf_.x.size() < kStateDimCv) return true;
  bool r_ok = true;
  for (int i = 0; i < std::min(armor_num_, 4); ++i) {
    const double r = ekf_.x[S_R0 + i];
    r_ok = r_ok && std::isfinite(r) && (r > 0.05 && r < 0.5);
  }
  if (r_ok) return false;

#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::log(
    "DEBUG", "[TrackState] r=[{:.3f},{:.3f},{:.3f},{:.3f}], h=[{:.3f},{:.3f},{:.3f}]",
    ekf_.x[S_R0], ekf_.x[S_R1], ekf_.x[S_R2], ekf_.x[S_R3], ekf_.x[S_H1], ekf_.x[S_H2],
    ekf_.x[S_H3]);
#endif
  return true;
}

bool TrackState::bad_converge() const
{
  if (ekf_.window_size == 0) return false;
  return std::accumulate(
           ekf_.recent_nis_failures.begin(), ekf_.recent_nis_failures.end(), 0) >=
         (0.4 * static_cast<double>(ekf_.window_size));
}

void TrackState::set_outpost_anchor_params(bool enabled, int min_count, double sigma_gate)
{
  outpost_anchor_enabled_ = enabled;
  outpost_anchor_min_count_ = std::max(2, min_count);
  outpost_anchor_sigma_gate_ =
    (std::isfinite(sigma_gate) && sigma_gate > 0.0) ? sigma_gate : kAnchorSigmaGateDefault;
}

TrackState::TrackDebugState TrackState::track_debug_state() const
{
  TrackDebugState st;
  st.is_switch = is_switch_;
  st.converged = is_converged_;
  st.last_id = last_id;
  st.armor_num = armor_num_;
  st.update_count = update_count_;
  st.switch_count = switch_count_;
  return st;
}

TrackState::OutpostDebugState TrackState::outpost_debug_state() const
{
  OutpostDebugState st;
  st.enabled = outpost_anchor_enabled_;
  st.locked = outpost_anchor_locked_;
  st.lvl_slot = outpost_lvl_slot_;
  st.slot_count = outpost_slot_count_;
  st.slot_mean = outpost_slot_mean_;
  st.last_obs_id = outpost_last_obs_id_;
  st.last_e_z = outpost_last_e_z_;
  st.sigma_gate = outpost_anchor_sigma_gate_;
  return st;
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

void TrackState::force_converged_for_test(int update_count)
{
  update_count_ = update_count;
  is_converged_ = true;
}

Eigen::Vector3d TrackState::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  if (!SP_CHECK(id >= 0 && id < armor_num_)) return {NAN, NAN, NAN};
  if (!SP_CHECK(x.size() >= kStateDimCv)) return {NAN, NAN, NAN};

  const double angle = tools::limit_rad(x[S_YAW] + id * 2 * CV_PI / armor_num_);
  const double r = x[S_R0 + id];
  const double armor_x = x[S_X] - r * std::cos(angle);
  const double armor_y = x[S_Y] - r * std::sin(angle);

  const bool use_level = (armor_num_ == 3) && (name == ArmorName::outpost);
  if (use_level) {
    const int level = outpost_anchor_locked_ ? outpost_lvl_slot_[id] : ((id + 1) % 3);
    const double armor_z = x[S_Z] + (level - 1) * kOutpostLevelDu;
    return {armor_x, armor_y, armor_z};
  }

  const double armor_z = x[S_Z] + (id == 0 ? 0.0 : x[S_H1 + id - 1]);
  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd TrackState::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  if (!SP_CHECK(id >= 0 && id < armor_num_) || !SP_CHECK(x.size() >= kStateDimCv)) {
    return Eigen::MatrixXd::Zero(4, std::max<int>(kStateDimCv, static_cast<int>(x.size())));
  }

  const double angle = tools::limit_rad(x[S_YAW] + id * 2 * CV_PI / armor_num_);
  const double r = x[S_R0 + id];
  const double dx_da = r * std::sin(angle);
  const double dy_da = -r * std::cos(angle);
  const double dx_dr = -std::cos(angle);
  const double dy_dr = -std::sin(angle);

  Eigen::MatrixXd H_armor_xyza = Eigen::MatrixXd::Zero(4, x.size());
  H_armor_xyza(0, S_X) = 1.0;
  H_armor_xyza(0, S_YAW) = dx_da;
  H_armor_xyza(0, S_R0 + id) = dx_dr;
  H_armor_xyza(1, S_Y) = 1.0;
  H_armor_xyza(1, S_YAW) = dy_da;
  H_armor_xyza(1, S_R0 + id) = dy_dr;
  H_armor_xyza(2, S_Z) = 1.0;
  const bool use_level = (armor_num_ == 3) && (name == ArmorName::outpost);
  if (!use_level && id != 0) H_armor_xyza(2, S_H1 + id - 1) = 1.0;
  H_armor_xyza(3, S_YAW) = 1.0;

  const Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  const Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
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
