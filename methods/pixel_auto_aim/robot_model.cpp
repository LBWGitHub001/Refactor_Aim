#include "methods/pixel_auto_aim/robot_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tools/math_tools.hpp"

namespace pixel_auto_aim
{
namespace
{
bool is_3_armor_building(auto_aim::ArmorName name)
{
  return name == auto_aim::ArmorName::outpost || name == auto_aim::ArmorName::base;
}
}  // namespace

PixelRobotModel::PixelRobotModel(
  auto_aim::ArmorName name, auto_aim::ArmorType type, auto_aim::ArmorPriority priority,
  const PixelRobotConfig & config)
{
  configure(name, type, priority, config);
}

void PixelRobotModel::configure(
  auto_aim::ArmorName name, auto_aim::ArmorType type, auto_aim::ArmorPriority priority,
  const PixelRobotConfig & config)
{
  name_ = name;
  armor_type_ = type;
  priority_ = priority;
  armor_num_ = is_3_armor_building(name) ? 3 : 4;
  config_ = config;
  visible_.fill(false);
}

double PixelRobotModel::armor_pitch() const
{
  return (name_ == auto_aim::ArmorName::outpost) ? kOutpostArmorPitchRad : kNormalArmorPitchRad;
}

double PixelRobotModel::armor_width() const
{
  return (armor_type_ == auto_aim::ArmorType::big) ? kBigArmorWidth : kSmallArmorWidth;
}

double PixelRobotModel::radius_for_armor(int armor_idx) const
{
  if (armor_num_ == 3) return x_[S_RF];
  return (armor_idx % 2 == 0) ? x_[S_RF] : x_[S_RL];
}

double PixelRobotModel::height_for_armor(int armor_idx) const
{
  if (armor_num_ == 3) return 0.0;
  return (armor_idx % 2 == 0) ? 0.0 : x_[S_HL];
}

void PixelRobotModel::clamp_state()
{
  x_[S_YAW] = tools::limit_rad(x_[S_YAW]);
  x_[S_RF] = std::clamp(x_[S_RF], config_.radius_forward_min, config_.radius_forward_max);
  if (armor_num_ == 4) {
    x_[S_RL] = std::clamp(x_[S_RL], config_.radius_lateral_min, config_.radius_lateral_max);
    x_[S_HL] = std::clamp(x_[S_HL], config_.height_lateral_min, config_.height_lateral_max);
  } else {
    x_[S_RL] = x_[S_RF];
    x_[S_HL] = 0.0;
  }
}

std::pair<Eigen::Vector3d, Eigen::Vector3d> PixelRobotModel::lightbar_endpoints_world(
  int bar_id) const
{
  const int armor_idx = bar_id / 2;
  const int side = bar_id % 2;  // 0: left (sy=+1, tl/bl), 1: right (sy=-1, tr/br)
  const double sy = (side == 0) ? 1.0 : -1.0;

  const double phi =
    tools::limit_rad(x_[S_YAW] + armor_idx * 2.0 * M_PI / static_cast<double>(armor_num_));
  const double c_phi = std::cos(phi);
  const double s_phi = std::sin(phi);
  const double beta = armor_pitch();
  const double s_beta = std::sin(beta);
  const double c_beta = std::cos(beta);

  const double r_i = radius_for_armor(armor_idx);
  const double h_i = height_for_armor(armor_idx);
  const double hw = 0.5 * armor_width();
  const double hl = 0.5 * kLightbarLength;

  const Eigen::Vector3d p_a(x_[S_X] - r_i * c_phi, x_[S_Y] - r_i * s_phi, x_[S_Z] + h_i);
  const Eigen::Vector3d y_a(-s_phi, c_phi, 0.0);
  const Eigen::Vector3d z_a(c_phi * s_beta, s_phi * s_beta, c_beta);

  return {p_a + sy * hw * y_a + hl * z_a, p_a + sy * hw * y_a - hl * z_a};
}

Eigen::Matrix<double, 4, PixelRobotModel::kStateDim> PixelRobotModel::observation_jacobian(
  int bar_id, const PixelCameraModel & cam) const
{
  Eigen::Matrix<double, 4, kStateDim> H = Eigen::Matrix<double, 4, kStateDim>::Zero();
  if (bar_id < 0 || bar_id >= 2 * armor_num_) return H;

  const int armor_idx = bar_id / 2;
  const int side = bar_id % 2;
  const double sy = (side == 0) ? 1.0 : -1.0;

  const double phi =
    tools::limit_rad(x_[S_YAW] + armor_idx * 2.0 * M_PI / static_cast<double>(armor_num_));
  const double c_phi = std::cos(phi);
  const double s_phi = std::sin(phi);
  const double beta = armor_pitch();
  const double s_beta = std::sin(beta);
  const double c_beta = std::cos(beta);

  const double r_i = radius_for_armor(armor_idx);
  const double h_i = height_for_armor(armor_idx);
  const double hw = 0.5 * armor_width();
  const double hl = 0.5 * kLightbarLength;

  const Eigen::Vector3d p_a(x_[S_X] - r_i * c_phi, x_[S_Y] - r_i * s_phi, x_[S_Z] + h_i);
  const Eigen::Vector3d y_a(-s_phi, c_phi, 0.0);
  const Eigen::Vector3d z_a(c_phi * s_beta, s_phi * s_beta, c_beta);

  const Eigen::Matrix3d & R_w2c = cam.R_world2camera();
  const Eigen::Vector3d & t_c = cam.camera_position_world();

  const std::array<double, 2> sz_vals{1.0, -1.0};
  for (int ep = 0; ep < 2; ++ep) {
    const double sz = sz_vals[static_cast<std::size_t>(ep)];
    const Eigen::Vector3d p_w = p_a + sy * hw * y_a + sz * hl * z_a;
    const Eigen::Vector3d p_c = R_w2c * (p_w - t_c);
    if (p_c.z() <= 0.1) {
      continue;
    }

    Eigen::Matrix<double, 3, kStateDim> dpw_dx = Eigen::Matrix<double, 3, kStateDim>::Zero();
    dpw_dx(0, S_X) = 1.0;
    dpw_dx(1, S_Y) = 1.0;
    dpw_dx(2, S_Z) = 1.0;

    dpw_dx(0, S_YAW) = r_i * s_phi - sy * hw * c_phi - sz * hl * s_phi * s_beta;
    dpw_dx(1, S_YAW) = -r_i * c_phi - sy * hw * s_phi + sz * hl * c_phi * s_beta;

    if (armor_num_ == 3 || (armor_idx % 2 == 0)) {
      dpw_dx(0, S_RF) = -c_phi;
      dpw_dx(1, S_RF) = -s_phi;
    } else {
      dpw_dx(0, S_RL) = -c_phi;
      dpw_dx(1, S_RL) = -s_phi;
      dpw_dx(2, S_HL) = 1.0;
    }

    const Eigen::Matrix<double, 2, 3> J_proj = cam.project_jacobian(p_c);
    H.block<2, kStateDim>(ep * 2, 0) = J_proj * R_w2c * dpw_dx;
  }

  return H;
}

void PixelRobotModel::refresh_observable(const PixelCameraModel & cam)
{
  visible_.fill(false);
  debug_.predicted_armors_2d.clear();
  debug_.tracked_lightbars.clear();

  const double beta = armor_pitch();
  const double c_beta = std::cos(beta);
  const double s_beta = std::sin(beta);
  const double cos_part = std::cos(config_.yaw_part_max_rad);
  const Eigen::Vector3d cam_pos = cam.camera_position_world();

  for (int i = 0; i < armor_num_; ++i) {
    const double phi =
      tools::limit_rad(x_[S_YAW] + i * 2.0 * M_PI / static_cast<double>(armor_num_));
    const double r_i = radius_for_armor(i);
    const double h_i = height_for_armor(i);
    const Eigen::Vector3d p_a(
      x_[S_X] - r_i * std::cos(phi), x_[S_Y] - r_i * std::sin(phi), x_[S_Z] + h_i);

    // 板面外法向（背离机器人中心指向相机）: -R_armor2world * UnitX
    const Eigen::Vector3d outward(-std::cos(phi) * c_beta, -std::sin(phi) * c_beta, s_beta);
    const Eigen::Vector3d to_cam = cam_pos - p_a;
    const double to_cam_norm = to_cam.norm();
    const bool facing_ok =
      (to_cam_norm > 1e-6) && (outward.dot(to_cam / to_cam_norm) >= cos_part);

    const auto [l_u, l_l] = lightbar_endpoints_world(2 * i);
    const auto [r_u, r_l] = lightbar_endpoints_world(2 * i + 1);
    const auto pl_u = cam.project_world_point(l_u);
    const auto pl_l = cam.project_world_point(l_l);
    const auto pr_u = cam.project_world_point(r_u);
    const auto pr_l = cam.project_world_point(r_l);

    if (pl_u.valid && pl_l.valid) {
      pred_upper_[static_cast<std::size_t>(2 * i)] = pl_u.uv;
      pred_lower_[static_cast<std::size_t>(2 * i)] = pl_l.uv;
      if (facing_ok) {
        visible_[static_cast<std::size_t>(2 * i)] = true;
        debug_.tracked_lightbars.emplace_back(2 * i, 0.5 * (pl_u.uv + pl_l.uv));
      }
    }
    if (pr_u.valid && pr_l.valid) {
      pred_upper_[static_cast<std::size_t>(2 * i + 1)] = pr_u.uv;
      pred_lower_[static_cast<std::size_t>(2 * i + 1)] = pr_l.uv;
      if (facing_ok) {
        visible_[static_cast<std::size_t>(2 * i + 1)] = true;
        debug_.tracked_lightbars.emplace_back(2 * i + 1, 0.5 * (pr_u.uv + pr_l.uv));
      }
    }

    if (facing_ok && pl_u.valid && pl_l.valid && pr_u.valid && pr_l.valid) {
      debug_.predicted_armors_2d.push_back({pl_u.uv, pr_u.uv, pr_l.uv, pl_l.uv});
    }
  }
}

bool PixelRobotModel::init(const std::vector<PixelArmor2d> & armors, const PixelCameraModel & cam)
{
  if (armors.empty() || !cam.calibrated()) return false;

  // 选像素宽度最大的候选装甲板做单次 IPPE PnP 初始化
  const PixelArmor2d * best = nullptr;
  double best_width = -1.0;
  for (const auto & a : armors) {
    const double w = (a.raw_points[1] - a.raw_points[0]).norm();
    if (w > best_width) {
      best_width = w;
      best = &a;
    }
  }
  if (!best) return false;

  armor_type_ = best->type;
  priority_ = best->priority;

  const auto pose = cam.solve_initial_pnp(*best);
  if (!pose.valid) return false;

  double r0 = config_.default_radius;
  if (name_ == auto_aim::ArmorName::outpost) {
    r0 = config_.outpost_radius;
  } else if (name_ == auto_aim::ArmorName::base) {
    r0 = config_.base_radius;
  }

  auto count_visible_armors = [this, &cam]() {
    refresh_observable(cam);
    int cnt = 0;
    for (int i = 0; i < armor_num_; ++i) {
      if (visible_[static_cast<std::size_t>(2 * i)] && visible_[static_cast<std::size_t>(2 * i + 1)]) {
        ++cnt;
      }
    }
    return cnt;
  };

  const double yaw_a = tools::limit_rad(pose.yaw_world);
  const double yaw_b = tools::limit_rad(pose.yaw_world + M_PI);

  x_.setZero();
  x_[S_X] = pose.xyz_world.x() + r0 * std::cos(yaw_a);
  x_[S_Y] = pose.xyz_world.y() + r0 * std::sin(yaw_a);
  x_[S_Z] = pose.xyz_world.z();
  x_[S_YAW] = yaw_a;
  x_[S_RF] = r0;
  x_[S_RL] = r0;
  x_[S_HL] = 0.0;
  const int vis_a = count_visible_armors();

  const Eigen::Matrix<double, kStateDim, 1> x_alt = [&]() {
    Eigen::Matrix<double, kStateDim, 1> tmp = Eigen::Matrix<double, kStateDim, 1>::Zero();
    tmp[S_X] = pose.xyz_world.x() + r0 * std::cos(yaw_b);
    tmp[S_Y] = pose.xyz_world.y() + r0 * std::sin(yaw_b);
    tmp[S_Z] = pose.xyz_world.z();
    tmp[S_YAW] = yaw_b;
    tmp[S_RF] = r0;
    tmp[S_RL] = r0;
    return tmp;
  }();
  const Eigen::Matrix<double, kStateDim, 1> x_orig = x_;
  x_ = x_alt;
  const int vis_b = count_visible_armors();
  if (vis_b <= vis_a) {
    x_ = x_orig;
  }

  P_.setZero();
  P_(S_X, S_X) = 0.5;
  P_(S_Y, S_Y) = 0.5;
  P_(S_Z, S_Z) = 0.5;
  P_(S_VX, S_VX) = 16.0;
  P_(S_VY, S_VY) = 16.0;
  P_(S_VZ, S_VZ) = 4.0;
  P_(S_YAW, S_YAW) = 0.4;
  P_(S_W, S_W) = 64.0;
  if (armor_num_ == 3) {
    P_(S_RF, S_RF) = 1e-6;
    P_(S_RL, S_RL) = 1e-6;
    P_(S_HL, S_HL) = 1e-6;
  } else {
    P_(S_RF, S_RF) = 0.008;
    P_(S_RL, S_RL) = 0.008;
    P_(S_HL, S_HL) = 0.012;
  }

  update_count_ = 0;
  initialized_ = true;
  debug_ = PixelTrackedDebug{};
  refresh_observable(cam);
  return true;
}

void PixelRobotModel::predict(double dt, const PixelCameraModel & cam)
{
  if (!initialized_ || !std::isfinite(dt) || dt < 0.0) return;

  Eigen::Matrix<double, kStateDim, kStateDim> F =
    Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
  F(S_X, S_VX) = dt;
  F(S_Y, S_VY) = dt;
  F(S_Z, S_VZ) = dt;
  F(S_YAW, S_W) = dt;

  x_ = F * x_;
  x_[S_YAW] = tools::limit_rad(x_[S_YAW]);

  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt3 * dt;

  Eigen::Matrix<double, kStateDim, kStateDim> Q =
    Eigen::Matrix<double, kStateDim, kStateDim>::Zero();

  auto add_cv_block = [&](int pos, int vel, double q_acc) {
    Q(pos, pos) += q_acc * (0.25 * dt4);
    Q(pos, vel) += q_acc * (0.5 * dt3);
    Q(vel, pos) += q_acc * (0.5 * dt3);
    Q(vel, vel) += q_acc * dt2;
  };
  add_cv_block(S_X, S_VX, config_.q_acc_xy);
  add_cv_block(S_Y, S_VY, config_.q_acc_xy);
  add_cv_block(S_Z, S_VZ, config_.q_acc_z);
  add_cv_block(S_YAW, S_W, config_.q_acc_yaw);

  if (armor_num_ == 4) {
    Q(S_RF, S_RF) += config_.q_geom_r * dt;
    Q(S_RL, S_RL) += config_.q_geom_r * dt;
    Q(S_HL, S_HL) += config_.q_geom_h * dt;
  } else {
    Q(S_RF, S_RF) += 1e-8 * dt;
  }

  P_ = F * P_ * F.transpose() + Q;
  P_ = 0.5 * (P_ + P_.transpose());
  refresh_observable(cam);
}

bool PixelRobotModel::update_lightbar(
  const Eigen::Vector2d & obs_upper, const Eigen::Vector2d & obs_lower, int bar_id,
  const PixelCameraModel & cam)
{
  if (bar_id < 0 || bar_id >= 2 * armor_num_) return false;
  if (!visible_[static_cast<std::size_t>(bar_id)]) return false;

  const auto [p_u, p_l] = lightbar_endpoints_world(bar_id);
  const auto proj_u = cam.project_world_point(p_u);
  const auto proj_l = cam.project_world_point(p_l);
  if (!proj_u.valid || !proj_l.valid) return false;

  Eigen::Matrix<double, 4, 1> y;
  y << obs_upper.x() - proj_u.uv.x(), obs_upper.y() - proj_u.uv.y(),
       obs_lower.x() - proj_l.uv.x(), obs_lower.y() - proj_l.uv.y();
  if (!y.allFinite()) return false;

  const Eigen::Matrix<double, 4, kStateDim> H = observation_jacobian(bar_id, cam);
  if (!H.allFinite()) return false;

  const double obs_var = std::max(config_.pixel_obs_var, 1e-4);
  Eigen::Matrix4d R = Eigen::Matrix4d::Identity() * obs_var;
  Eigen::Matrix4d S0 = H * P_ * H.transpose() + R;
  S0 = 0.5 * (S0 + S0.transpose());

  Eigen::LDLT<Eigen::Matrix4d> ldlt0(S0);
  if (ldlt0.info() != Eigen::Success) return false;
  const double nis = y.dot(ldlt0.solve(y));
  if (!std::isfinite(nis) || nis > config_.nis_gate) {
    ++debug_.rejected_lightbars;
    return false;
  }
  debug_.last_max_nis = std::max(debug_.last_max_nis, nis);

  // Huber 鲁棒缩放
  bool scaled = false;
  const double hk = std::max(config_.huber_k, 1e-3);
  for (int k = 0; k < 4; ++k) {
    const double std_k = std::sqrt(std::max(S0(k, k), 1e-9));
    const double r_norm = std::abs(y[k]) / std_k;
    if (r_norm > hk) {
      const double factor = (r_norm / hk) * (r_norm / hk);
      R(k, k) *= factor;
      scaled = true;
    }
  }

  Eigen::Matrix4d S = scaled ? Eigen::Matrix4d(0.5 * ((H * P_ * H.transpose() + R) + (H * P_ * H.transpose() + R).transpose())) : S0;
  Eigen::LDLT<Eigen::Matrix4d> ldlt(S);
  if (ldlt.info() != Eigen::Success) return false;

  // S 为对称正定，K = P H^T S^{-1} = (S^{-1} H P)^T
  const Eigen::Matrix<double, kStateDim, 4> K = ldlt.solve(H * P_).transpose();
  if (!K.allFinite()) return false;

  x_ += K * y;
  clamp_state();

  const Eigen::Matrix<double, kStateDim, kStateDim> I =
    Eigen::Matrix<double, kStateDim, kStateDim>::Identity();
  const Eigen::Matrix<double, kStateDim, kStateDim> I_KH = I - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());

  refresh_observable(cam);
  return x_.allFinite() && P_.allFinite();
}

bool PixelRobotModel::correct(
  const std::vector<PixelArmor2d> & armors, const std::vector<PixelLightbar2d> & extra_lightbars,
  const PixelCameraModel & cam)
{
  if (!initialized_) return false;
  debug_.last_max_nis = 0.0;
  debug_.rejected_lightbars = 0;

  refresh_observable(cam);
  if (armors.empty() && extra_lightbars.empty()) return false;

  // 1. 锚板匹配（四角点去畸变像素误差和最小）
  int anchor_obs_idx = -1;
  int anchor_armor_id = -1;
  double best_sq_err = std::numeric_limits<double>::infinity();

  for (std::size_t m = 0; m < armors.size(); ++m) {
    const auto & obs = armors[m].undist_points;
    for (int i = 0; i < armor_num_; ++i) {
      if (!visible_[static_cast<std::size_t>(2 * i)] || !visible_[static_cast<std::size_t>(2 * i + 1)]) {
        continue;
      }
      const double e0 = (obs[0] - pred_upper_[static_cast<std::size_t>(2 * i)]).squaredNorm();
      const double e1 = (obs[1] - pred_upper_[static_cast<std::size_t>(2 * i + 1)]).squaredNorm();
      const double e2 = (obs[2] - pred_lower_[static_cast<std::size_t>(2 * i + 1)]).squaredNorm();
      const double e3 = (obs[3] - pred_lower_[static_cast<std::size_t>(2 * i)]).squaredNorm();
      const double sum = e0 + e1 + e2 + e3;
      if (sum < best_sq_err) {
        best_sq_err = sum;
        anchor_obs_idx = static_cast<int>(m);
        anchor_armor_id = i;
      }
    }
  }

  if (anchor_obs_idx < 0 || anchor_armor_id < 0) return false;

  // 计算平均单角点误差并执行硬门限
  {
    const auto & obs = armors[static_cast<std::size_t>(anchor_obs_idx)].undist_points;
    const double mean_err = 0.25 * (
      (obs[0] - pred_upper_[static_cast<std::size_t>(2 * anchor_armor_id)]).norm() +
      (obs[1] - pred_upper_[static_cast<std::size_t>(2 * anchor_armor_id + 1)]).norm() +
      (obs[2] - pred_lower_[static_cast<std::size_t>(2 * anchor_armor_id + 1)]).norm() +
      (obs[3] - pred_lower_[static_cast<std::size_t>(2 * anchor_armor_id)]).norm());
    if (!std::isfinite(mean_err) || mean_err > config_.max_anchor_corner_err_px) {
      return false;
    }
  }

  // 2. 拆解灯条观测并按 upper.x 升序排序
  struct BarObs
  {
    Eigen::Vector2d upper;
    Eigen::Vector2d lower;
    int anchor_role = 0;  // 0: other, 1: anchor left, 2: anchor right
  };

  std::vector<BarObs> bars;
  bars.reserve(armors.size() * 2 + extra_lightbars.size());
  for (std::size_t m = 0; m < armors.size(); ++m) {
    const auto & u = armors[m].undist_points;
    const bool is_anchor = (static_cast<int>(m) == anchor_obs_idx);
    bars.push_back({u[0], u[3], is_anchor ? 1 : 0});
    bars.push_back({u[1], u[2], is_anchor ? 2 : 0});
  }
  for (const auto & lb : extra_lightbars) {
    bars.push_back({lb.upper, lb.lower, 0});
  }

  std::sort(bars.begin(), bars.end(), [](const BarObs & a, const BarObs & b) {
    return a.upper.x() < b.upper.x();
  });

  int left_idx = -1;
  int right_idx = -1;
  for (std::size_t k = 0; k < bars.size(); ++k) {
    if (bars[k].anchor_role == 1) left_idx = static_cast<int>(k);
    if (bars[k].anchor_role == 2) right_idx = static_cast<int>(k);
  }
  if (left_idx < 0 || right_idx < 0) return false;

  const int total_bars = 2 * armor_num_;
  const int anchor_left_id = 2 * anchor_armor_id;
  const int anchor_right_id = 2 * anchor_armor_id + 1;

  // 3. 逐灯条串行更新（先更新锚板左右灯条，再向两侧递推编号）
  int updated = 0;
  if (update_lightbar(bars[static_cast<std::size_t>(left_idx)].upper,
                      bars[static_cast<std::size_t>(left_idx)].lower, anchor_left_id, cam)) {
    ++updated;
  }
  if (update_lightbar(bars[static_cast<std::size_t>(right_idx)].upper,
                      bars[static_cast<std::size_t>(right_idx)].lower, anchor_right_id, cam)) {
    ++updated;
  }

  const int min_anchor_pos = std::min(left_idx, right_idx);
  const int max_anchor_pos = std::max(left_idx, right_idx);
  int cur_id = anchor_left_id;
  for (int k = min_anchor_pos - 1; k >= 0; --k) {
    cur_id = (cur_id - 1 + total_bars) % total_bars;
    if (update_lightbar(bars[static_cast<std::size_t>(k)].upper,
                        bars[static_cast<std::size_t>(k)].lower, cur_id, cam)) {
      ++updated;
    }
  }
  cur_id = anchor_right_id;
  for (int k = max_anchor_pos + 1; k < static_cast<int>(bars.size()); ++k) {
    cur_id = (cur_id + 1) % total_bars;
    if (update_lightbar(bars[static_cast<std::size_t>(k)].upper,
                        bars[static_cast<std::size_t>(k)].lower, cur_id, cam)) {
      ++updated;
    }
  }

  if (updated > 0) {
    ++update_count_;
    return true;
  }
  return false;
}

bool PixelRobotModel::converged() const
{
  if (!initialized_ || diverged()) return false;
  if (update_count_ < config_.min_converge_updates) return false;
  const double max_cov_xy = std::max(P_(S_X, S_X), P_(S_Y, S_Y));
  return std::isfinite(max_cov_xy) && max_cov_xy <= config_.max_converge_cov_xy;
}

bool PixelRobotModel::diverged() const
{
  if (!initialized_) return true;
  if (!x_.allFinite() || !P_.allFinite()) return true;
  if (x_[S_RF] < 0.05 || x_[S_RF] > 0.50) return true;
  if (armor_num_ == 4 && (x_[S_RL] < 0.05 || x_[S_RL] > 0.50)) return true;
  if (P_(S_X, S_X) > 25.0 || P_(S_Y, S_Y) > 25.0) return true;
  return false;
}

PixelRobotState PixelRobotModel::state() const
{
  PixelRobotState s;
  s.x = x_[S_X];
  s.y = x_[S_Y];
  s.z = x_[S_Z];
  s.vx = x_[S_VX];
  s.vy = x_[S_VY];
  s.vz = x_[S_VZ];
  s.yaw = x_[S_YAW];
  s.omega = x_[S_W];
  s.radius_forward = x_[S_RF];
  s.radius_lateral = (armor_num_ == 4) ? x_[S_RL] : x_[S_RF];
  s.height_lateral = (armor_num_ == 4) ? x_[S_HL] : 0.0;
  return s;
}

auto_aim::TrackState PixelRobotModel::to_track_state(
  std::chrono::steady_clock::time_point timestamp) const
{
  Eigen::Matrix<double, 15, 1> x15;
  Eigen::Matrix<double, 15, 1> p15;

  const double rf = x_[S_RF];
  const double rl = (armor_num_ == 4) ? x_[S_RL] : rf;
  const double hl = (armor_num_ == 4) ? x_[S_HL] : 0.0;
  const double h1 = (armor_num_ == 4) ? hl : 0.0;
  const double h2 = 0.0;
  const double h3 = (armor_num_ == 4) ? hl : 0.0;

  x15 << x_[S_X], x_[S_VX], x_[S_Y], x_[S_VY], x_[S_Z], x_[S_VZ], x_[S_YAW], x_[S_W],
         rf, rl, rf, rl, h1, h2, h3;

  const double prf = std::max(P_(S_RF, S_RF), 1e-9);
  const double prl = (armor_num_ == 4) ? std::max(P_(S_RL, S_RL), 1e-9) : prf;
  const double phl = (armor_num_ == 4) ? std::max(P_(S_HL, S_HL), 1e-9) : 1e-9;

  p15 << std::max(P_(S_X, S_X), 1e-9), std::max(P_(S_VX, S_VX), 1e-9),
         std::max(P_(S_Y, S_Y), 1e-9), std::max(P_(S_VY, S_VY), 1e-9),
         std::max(P_(S_Z, S_Z), 1e-9), std::max(P_(S_VZ, S_VZ), 1e-9),
         std::max(P_(S_YAW, S_YAW), 1e-9), std::max(P_(S_W, S_W), 1e-9),
         prf, prl, prf, prl, phl, 1e-9, phl;

  return auto_aim::TrackState::from_kinematic_state(
    x15, p15, timestamp, armor_num_, name_, armor_type_, priority_, update_count_, converged());
}

void PixelRobotModel::set_state_for_test(
  const Eigen::Matrix<double, kStateDim, 1> & x,
  const Eigen::Matrix<double, kStateDim, kStateDim> & P, const PixelCameraModel & cam)
{
  x_ = x;
  P_ = 0.5 * (P + P.transpose());
  initialized_ = true;
  refresh_observable(cam);
}

}  // namespace pixel_auto_aim
