#include "methods/planner/planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

#include "methods/planner/ballistics_poly.hpp"
#include "methods/planner/trajectory.hpp"
#include "tools/checks.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
constexpr int kShootOffset = 2;
constexpr int kLocalVelWindow = 3;
constexpr int kYawWarmMaxIter = 50;
constexpr int kYawColdMaxIter = 60;
constexpr int kPitchMaxIter = 30;
constexpr double kKSkipEnterWFilt = 3.5;
constexpr double kKSkipEnterVyaw = 3.0;
constexpr double kKSkipExitWFilt = 2.5;
constexpr double kKSkipExitVyaw = 2.0;

int wrap_plate_id(int id, int armor_num) { return ((id % armor_num) + armor_num) % armor_num; }

struct SubstepBlend
{
  int idx = 0;
  double weight = 0.0;
};

SubstepBlend compute_substep_blend(int i, double frac)
{
  const double f = std::clamp(frac, 0.0, 1.0);
  if (f < 0.5) {
    return {i - 1, 0.5 - f};
  }
  return {i, 1.5 - f};
}

double median_value(std::vector<double> & vals)
{
  if (vals.empty()) return 0.0;
  const size_t mid = vals.size() / 2;
  std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
  return vals[mid];
}

template <typename RefRow>
double compute_v0_median(const RefRow & ref, bool wrap_rad)
{
  const int n_local = std::min(kLocalVelWindow, HORIZON - 1);
  std::vector<double> steps;
  steps.reserve(n_local);
  for (int i = 0; i < n_local; ++i) {
    const double diff = ref(0, i + 1) - ref(0, i);
    steps.push_back((wrap_rad ? tools::limit_rad(diff) : diff) / DT);
  }
  return median_value(steps);
}
}  // namespace

Planner::Planner(const PlannerParams & params)
{
  apply_params(params);
  setup_yaw_solver(params);
  setup_pitch_solver(params);
}

void Planner::apply_params(const PlannerParams & params)
{
  yaw_offset_ = params.yaw_offset;
  pitch_offset_ = params.pitch_offset;
  fire_thresh_ = params.fire_thresh;
  fire_thresh_linear_ = params.fire_thresh_linear;
  fire_dist_min_ = std::max(0.05, params.fire_dist_min);
  fire_thresh_min_ = params.fire_thresh_min;
  fire_thresh_max_ = params.fire_thresh_max;
  decision_speed_ = params.decision_speed;
  high_speed_delay_time_ = params.high_speed_delay_time;
  low_speed_delay_time_ = params.low_speed_delay_time;
  feeder_delay_time_ = std::max(0.0, params.feeder_delay_time);
  max_yaw_acc_ = params.max_yaw_acc;

  k_skip_enabled_ = params.k_skip_enabled;
  lock_alpha_rad_ = params.lock_alpha_rad;
  k_skip_w_u_ = params.k_skip_w_u;
  k_skip_w_wait_ = params.k_skip_w_wait;
  k_skip_switch_penalty_ = params.k_skip_switch_penalty;
  yaw_tol_linear_ = params.yaw_tol_linear;

  tools::configure_ballistics(
    params.ballistics.model, params.ballistics.csv, params.ballistics.fallback_k,
    params.ballistics.x_range, params.ballistics.y_range);
}

bool Planner::can_fire(const Plan & plan, double gimbal_yaw, double gimbal_pitch) const
{
  if (!plan.control || !plan.fire) return false;
  const double yaw_err = tools::limit_rad(static_cast<double>(plan.target_yaw) - gimbal_yaw);
  // target_pitch 与 gimbal_pitch 均抬头为负，俯仰误差取差
  const double pitch_err = static_cast<double>(plan.target_pitch) - gimbal_pitch;
  return std::hypot(yaw_err, pitch_err) < fire_thresh(plan.dist);
}

void Planner::clear_lock_state()
{
  locked_plate_id_.reset();
  prev_plate_id_.reset();
  anchor_is_future_ = false;
}

void Planner::reset_k_skip()
{
  clear_lock_state();
  prev_k_ = 1;
  w_filt_ = 0.0;
  k_skip_active_ = false;
  lock_vyaw_sign_ = 0.0;
}

Planner::SolverWorkSnapshot Planner::SolverWorkSnapshot::capture(const TinySolver * solver)
{
  SolverWorkSnapshot snap;
  if (!solver || !solver->work) return snap;
  snap.x = solver->work->x;
  snap.u = solver->work->u;
  snap.v = solver->work->v;
  snap.vnew = solver->work->vnew;
  snap.z = solver->work->z;
  snap.znew = solver->work->znew;
  snap.g = solver->work->g;
  snap.y = solver->work->y;
  return snap;
}

void Planner::SolverWorkSnapshot::restore(TinySolver * solver) const
{
  if (!solver || !solver->work || !valid()) return;
  solver->work->x = x;
  solver->work->u = u;
  solver->work->v = v;
  solver->work->vnew = vnew;
  solver->work->z = z;
  solver->work->znew = znew;
  solver->work->g = g;
  solver->work->y = y;
}

bool Planner::update_k_skip_active(int armor_num, double vyaw_eff)
{
  if (!k_skip_enabled_ || armor_num <= 1) {
    k_skip_active_ = false;
  } else if (!k_skip_active_ && w_filt_ >= kKSkipEnterWFilt && std::abs(vyaw_eff) >= kKSkipEnterVyaw) {
    k_skip_active_ = true;
  } else if (k_skip_active_ && (w_filt_ <= kKSkipExitWFilt || std::abs(vyaw_eff) <= kKSkipExitVyaw)) {
    k_skip_active_ = false;
  }
  return k_skip_active_;
}

void Planner::reset_solver_work(TinySolver * solver)
{
  if (!solver || !solver->work) return;
  solver->work->x.setZero();
  solver->work->u.setZero();
  solver->work->v.setZero();
  solver->work->vnew.setZero();
  solver->work->z.setZero();
  solver->work->znew.setZero();
  solver->work->g.setZero();
  solver->work->y.setZero();
}

double Planner::compute_base_dt(
  const TrackState & target, double * out_target_age, double * out_delay_time) const
{
  const double delay_time =
    std::abs(target.ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;
  const auto now = std::chrono::steady_clock::now();
  const double target_age = tools::delta_time(now, target.timestamp());
  if (out_target_age != nullptr) *out_target_age = target_age;
  if (out_delay_time != nullptr) *out_delay_time = delay_time;
  const auto future = now + std::chrono::microseconds(static_cast<int>(delay_time * 1e6));
  return std::clamp(tools::delta_time(future, target.timestamp()), 0.0, 0.5);
}

bool Planner::solve_hit_dt(
  const TrackState & target, double base_dt, double & bullet_speed, double & hit_dt,
  double & target_dist, bool log_warn) const
{
  if (log_warn ? !SP_CHECK_FINITE(base_dt, "plan: base_dt") : !std::isfinite(base_dt)) {
    return false;
  }

  if (bullet_speed < 10.0 || bullet_speed > 25.0) {
    bullet_speed = 22.0;
  }

  double fly_time = 0.0;
  target_dist = 0.0;
  for (int iter = 0; iter < 3; ++iter) {
    const Eigen::VectorXd x_pred = target.state_at(base_dt + fly_time);
    const auto armors_pred = target.armor_xyza(x_pred);
    if (log_warn ? !SP_CHECK(!armors_pred.empty()) : armors_pred.empty()) {
      return false;
    }
    Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
    double min_dist = 1e10;
    for (const auto & xyza : armors_pred) {
      const double dist = xyza.head<2>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        xyz = xyza.head<3>();
      }
    }
    target_dist = min_dist;
    const auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
    if (log_warn ? !SP_CHECK(!bullet_traj.unsolvable) : bullet_traj.unsolvable) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      if (log_warn) {
        omniscope::log("WARN", "Unsolvable target {:.2f}", bullet_speed);
      }
#endif
      return false;
    }
    if (
      log_warn ? !SP_CHECK_FINITE(bullet_traj.fly_time, "plan: fly_time")
               : !std::isfinite(bullet_traj.fly_time)) {
      return false;
    }
    const double next_fly = bullet_traj.fly_time + feeder_delay_time_;
    if (std::abs(next_fly - fly_time) < 1e-4) {
      fly_time = next_fly;
      break;
    }
    fly_time = next_fly;
  }

  hit_dt = base_dt + fly_time;
  return true;
}

Planner::ArmorTrajTable Planner::build_armor_traj_table(
  const TrackState & target, double hit_dt) const
{
  ArmorTrajTable table;
  const Eigen::VectorXd x_hit = target.state_at(hit_dt);
  const auto init_armors = target.armor_xyza(x_hit);
  const int armor_num = static_cast<int>(init_armors.size());
  table.armor_num = armor_num;
  if (armor_num <= 0) return table;

  table.center_xyz.resize(HORIZON);
  table.center_azim.resize(HORIZON, 0.0);
  table.r_plate.assign(armor_num, 0.2);
  table.azim.assign(armor_num, std::vector<double>(HORIZON, 0.0));
  table.alpha.assign(armor_num, std::vector<double>(HORIZON, 0.0));
  table.dist.assign(armor_num, std::vector<double>(HORIZON, 1.0));
  table.z.assign(armor_num, std::vector<double>(HORIZON, 0.0));
  table.closest_id.assign(HORIZON, 0);

  const double vyaw_est = (x_hit.size() > 7) ? x_hit[7] : 0.0;
  if (x_hit.size() >= 8 + armor_num) {
    for (int p = 0; p < armor_num; ++p) {
      table.r_plate[p] = std::max(0.05, x_hit[8 + p]);
    }
  } else {
    const double r_fallback = (x_hit.size() > 8) ? std::max(0.05, x_hit[8]) : 0.2;
    table.r_plate.assign(armor_num, r_fallback);
  }

  for (int i = 0; i < HORIZON; ++i) {
    const Eigen::VectorXd x = target.state_at(hit_dt + (i - HALF_HORIZON) * DT);
    const double cx = x[0];
    const double cy = x[2];
    const double cz = x[4];
    table.center_xyz[i] = Eigen::Vector3d(cx, cy, cz);
    table.center_azim[i] = std::atan2(cy, cx);

    const auto armors = target.armor_xyza(x);
    int best_p = 0;
    double best_d = 1e18;
    for (int p = 0; p < armor_num; ++p) {
      const auto & xyza = armors[p];
      const double d_xy = xyza.head<2>().norm();
      const double az = std::atan2(xyza.y(), xyza.x());
      table.azim[p][i] = tools::limit_rad(az + yaw_offset_);
      table.alpha[p][i] = tools::limit_rad(xyza[3] - az);
      table.dist[p][i] = d_xy;
      table.z[p][i] = xyza.z();
      if (d_xy < best_d) {
        best_d = d_xy;
        best_p = p;
      }
    }
    table.closest_id[i] = best_p;
  }

  const int i_lo = std::max(0, HALF_HORIZON - 1);
  const int i_hi = std::min(HORIZON - 1, HALF_HORIZON + 1);
  const double los_dot =
    tools::limit_rad(table.center_azim[i_hi] - table.center_azim[i_lo]) /
    std::max(1e-6, (i_hi - i_lo) * DT);
  table.vyaw_eff = vyaw_est - los_dot;

  return table;
}

Planner::KSkipYawRef Planner::build_kskip_yaw_ref(
  const ArmorTrajTable & table, int k, const KSkipAnchor & anchor, double ref_base) const
{
  KSkipYawRef out;
  const int armor_num = table.armor_num;
  out.lock_mask.assign(HORIZON, false);
  out.active_plates.assign(HORIZON, 0);
  out.in_hold.assign(HORIZON, false);

  if (k <= 1 || std::abs(table.vyaw_eff) < 1e-3 || armor_num <= 1) {
    for (int i = 0; i < HORIZON; ++i) {
      const int p = table.closest_id[i];
      out.yaw_ref(0, i) = tools::limit_rad(table.azim[p][i] - ref_base);
      out.lock_mask[i] = std::abs(table.alpha[p][i]) <= lock_alpha_rad_;
      out.active_plates[i] = p;
    }
    // 亚步长切板防混叠（CELL W=1）：在最近板切换采样点处按连续交点分数线性混合
    for (int i = 1; i < HORIZON; ++i) {
      if (table.closest_id[i] != table.closest_id[i - 1]) {
        const int p0 = table.closest_id[i - 1];
        const int p1 = table.closest_id[i];
        const double g0 = table.dist[p0][i - 1] - table.dist[p1][i - 1];
        const double g1 = table.dist[p0][i] - table.dist[p1][i];
        const double denom = g1 - g0;
        const double frac = (denom > 1e-12) ? (-g0 / denom) : 0.5;
        const SubstepBlend b = compute_substep_blend(i, frac);
        const double y0 = tools::limit_rad(table.azim[p0][b.idx] - ref_base);
        const double y1 = tools::limit_rad(table.azim[p1][b.idx] - ref_base);
        out.yaw_ref(0, b.idx) = y0 + b.weight * tools::limit_rad(y1 - y0);
      }
    }
    return out;
  }

  const double w_eff = table.vyaw_eff;
  const double w_abs = std::abs(w_eff);
  const double sgn_w = (w_eff >= 0.0) ? 1.0 : -1.0;
  const double t_plate = 2.0 * M_PI / (armor_num * w_abs);
  const double t_cycle = k * t_plate;
  const int step = (w_eff > 0.0) ? -k : k;

  const double alpha_0 = table.alpha[anchor.plate_id][HALF_HORIZON];
  const double alpha_unwrapped =
    (anchor.is_future && w_eff * alpha_0 > 0.0) ? (alpha_0 - sgn_w * 2.0 * M_PI) : alpha_0;
  const double t_center_0 = -alpha_unwrapped / w_eff;

  double t_center_prev = 0.0;
  if (anchor.prev_plate_id.has_value()) {
    const double alpha_prev = table.alpha[*anchor.prev_plate_id][HALF_HORIZON];
    const double alpha_prev_u =
      (w_eff * alpha_prev < 0.0) ? (alpha_prev + sgn_w * 2.0 * M_PI) : alpha_prev;
    t_center_prev = -alpha_prev_u / w_eff;
  }

  struct CycleSample
  {
    int plate_id = 0;
    double yaw_rel = 0.0;
    bool lock = false;
    bool hold = false;
  };

  auto eval_cycle_sample = [&](int idx, int m_val) -> CycleSample {
    const double t_i = (idx - HALF_HORIZON) * DT;
    const bool use_prev = (m_val == -1 && anchor.prev_plate_id.has_value());
    const int p_m = use_prev ? *anchor.prev_plate_id
                             : wrap_plate_id(anchor.plate_id + m_val * step, armor_num);
    const double t_c_m = use_prev ? t_center_prev : (t_center_0 + m_val * t_cycle);
    const double alpha_m = w_eff * (t_i - t_c_m);

    if (std::abs(alpha_m) <= 0.5 * M_PI) {
      return {
        p_m, tools::limit_rad(table.azim[p_m][idx] - ref_base),
        std::abs(table.alpha[p_m][idx]) <= lock_alpha_rad_, false};
    }

    const double alpha_clamp = (alpha_m > 0.0) ? (0.5 * M_PI) : (-0.5 * M_PI);
    const double los_i = table.center_azim[idx];
    const double cx = table.center_xyz[idx].x();
    const double cy = table.center_xyz[idx].y();
    const double r_p = table.r_plate[p_m];
    const double tx = cx - r_p * std::cos(los_i + alpha_clamp);
    const double ty = cy - r_p * std::sin(los_i + alpha_clamp);
    const double az = tools::limit_rad(std::atan2(ty, tx) + yaw_offset_);
    return {p_m, tools::limit_rad(az - ref_base), false, true};
  };

  std::array<int, HORIZON> m_arr{};
  for (int i = 0; i < HORIZON; ++i) {
    const double t_i = (i - HALF_HORIZON) * DT;
    const int m = static_cast<int>(std::llround((t_i - t_center_0) / t_cycle));
    m_arr[i] = m;
    const CycleSample s = eval_cycle_sample(i, m);
    out.active_plates[i] = s.plate_id;
    out.yaw_ref(0, i) = s.yaw_rel;
    out.lock_mask[i] = s.lock;
    out.in_hold[i] = s.hold;
  }

  // 亚步长切板防混叠（CELL W=1）：在周期边界切换采样点处按连续相位交点分数线性混合
  for (int i = 1; i < HORIZON; ++i) {
    if (std::abs(m_arr[i] - m_arr[i - 1]) == 1) {
      const double u0 = (((i - 1) - HALF_HORIZON) * DT - t_center_0) / t_cycle;
      const double u1 = ((i - HALF_HORIZON) * DT - t_center_0) / t_cycle;
      const double m_mid = 0.5 * (m_arr[i - 1] + m_arr[i]);
      const double du = u1 - u0;
      const double frac = (std::abs(du) > 1e-12) ? ((m_mid - u0) / du) : 0.5;
      const SubstepBlend b = compute_substep_blend(i, frac);
      const double y0 = eval_cycle_sample(b.idx, m_arr[i - 1]).yaw_rel;
      const double y1 = eval_cycle_sample(b.idx, m_arr[i]).yaw_rel;
      out.yaw_ref(0, b.idx) = y0 + b.weight * tools::limit_rad(y1 - y0);
    }
  }
  return out;
}

void Planner::solve_yaw_for_ref(
  const Eigen::Matrix<double, 1, HORIZON> & yaw_ref, Eigen::Matrix<double, 2, HORIZON> & x_out,
  Eigen::Matrix<double, 1, HORIZON - 1> & u_out, bool reset_work)
{
  if (reset_work) {
    reset_solver_work(yaw_solver_);
  }

  Eigen::VectorXd x0(2);
  x0 << yaw_ref(0, 0), compute_v0_median(yaw_ref, true);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref.row(0) = yaw_ref;
  yaw_solver_->work->Xref.row(1).setZero();
  yaw_solver_->settings->max_iter = reset_work ? kYawColdMaxIter : kYawWarmMaxIter;
  tiny_solve(yaw_solver_);

  x_out = yaw_solver_->work->x;
  u_out = yaw_solver_->work->u;
}

Planner::KSkipEvalResult Planner::select_k_via_mpc(
  const ArmorTrajTable & table, const KSkipAnchor & anchor, double ref_base, double min_dist)
{
  const int armor_num = table.armor_num;
  const double w_abs = std::max(1e-3, std::abs(table.vyaw_eff));
  const double t_plate = 2.0 * M_PI / (armor_num * w_abs);
  const double yaw_tol_cost = std::max(0.003, yaw_tol_linear_ / std::max(0.5, min_dist));

  bool has_best = false;
  double best_cost = 1e18;
  KSkipEvalResult best;
  KSkipEvalResult fallback_k1;
  SolverWorkSnapshot best_work;
  SolverWorkSnapshot fallback_k1_work;

  for (int k = 1; k <= armor_num; ++k) {
    KSkipEvalResult cand;
    cand.k_skip = k;
    cand.ref = build_kskip_yaw_ref(table, k, anchor, ref_base);
    solve_yaw_for_ref(cand.ref.yaw_ref, cand.x_yaw, cand.u_yaw, true);
    if (k == 1) {
      fallback_k1 = cand;
      fallback_k1_work = SolverWorkSnapshot::capture(yaw_solver_);
    }

    std::vector<int> s_idx;
    s_idx.reserve(HORIZON);
    for (int i = 5; i < HORIZON - 5; ++i) {
      if (cand.ref.lock_mask[i]) s_idx.push_back(i);
    }
    if (s_idx.size() < 3) {
      s_idx.clear();
      for (int i = 0; i < HORIZON; ++i) {
        if (cand.ref.lock_mask[i]) s_idx.push_back(i);
      }
    }

    if (s_idx.empty()) continue;

    double lock_err_sum = 0.0;
    for (int idx : s_idx) {
      const double e = (cand.x_yaw(0, idx) - cand.ref.yaw_ref(0, idx)) / yaw_tol_cost;
      lock_err_sum += e * e;
    }
    const double lock_err = lock_err_sum / static_cast<double>(s_idx.size());

    double u_sum = 0.0;
    const double a_norm = std::max(1.0, max_yaw_acc_);
    for (int i = 0; i < HORIZON - 1; ++i) {
      const double un = cand.u_yaw(0, i) / a_norm;
      u_sum += un * un;
    }
    const double u_cost = k_skip_w_u_ * (u_sum / static_cast<double>(HORIZON - 1));
    const double wait_cost = k_skip_w_wait_ * (k - 1) * t_plate;
    const double sw_cost = (k != prev_k_) ? k_skip_switch_penalty_ : 0.0;
    const double cost = lock_err + u_cost + wait_cost + sw_cost;

    if (!has_best || cost < best_cost) {
      has_best = true;
      best_cost = cost;
      best = std::move(cand);
      best_work = SolverWorkSnapshot::capture(yaw_solver_);
    }
  }

  if (has_best) {
    best_work.restore(yaw_solver_);
    return best;
  }
  fallback_k1_work.restore(yaw_solver_);
  return fallback_k1;
}

Planner::KSkipEvalResult Planner::solve_kskip_yaw(
  const ArmorTrajTable & table, double vyaw_est, double ref_base, int closest_now,
  double target_dist)
{
  const int armor_num = table.armor_num;
  KSkipEvalResult yaw_res;

  if (!update_k_skip_active(armor_num, table.vyaw_eff)) {
    clear_lock_state();
    prev_k_ = 1;
    yaw_res.k_skip = 1;
    yaw_res.ref = build_kskip_yaw_ref(table, 1, {closest_now, std::nullopt, false}, ref_base);
    solve_yaw_for_ref(yaw_res.ref.yaw_ref, yaw_res.x_yaw, yaw_res.u_yaw, false);
    return yaw_res;
  }

  if (locked_plate_id_.has_value() && lock_vyaw_sign_ * vyaw_est < -1.0) {
    clear_lock_state();
  }

  bool solved_here = false;
  bool boundary_triggered = false;

  if (!locked_plate_id_.has_value() || *locked_plate_id_ >= armor_num) {
    locked_plate_id_ = closest_now;
    prev_plate_id_.reset();
    anchor_is_future_ = false;
    lock_vyaw_sign_ = (vyaw_est >= 0.0) ? 1.0 : -1.0;
    shot_seq_++;
    boundary_triggered = true;
  } else {
    const double cur_alpha = table.alpha[*locked_plate_id_][HALF_HORIZON];
    if (anchor_is_future_ && std::abs(cur_alpha) <= 0.5 * M_PI) {
      anchor_is_future_ = false;
    }
    if (prev_plate_id_.has_value() && std::abs(cur_alpha) <= 0.5 * M_PI) {
      prev_plate_id_.reset();
    }

    if (
      !anchor_is_future_ &&
      ((vyaw_est > 0.0 && cur_alpha > lock_alpha_rad_) ||
       (vyaw_est < 0.0 && cur_alpha < -lock_alpha_rad_))) {
      const int exiting_plate = *locked_plate_id_;
      yaw_res =
        select_k_via_mpc(table, {exiting_plate, std::nullopt, false}, ref_base, target_dist);
      prev_k_ = yaw_res.k_skip;
      if (yaw_res.k_skip > 1) {
        const int step = (vyaw_est > 0.0) ? -yaw_res.k_skip : yaw_res.k_skip;
        prev_plate_id_ = exiting_plate;
        locked_plate_id_ = wrap_plate_id(exiting_plate + step, armor_num);
        anchor_is_future_ = true;
        shot_seq_++;
      } else {
        // 保持锁板状态并推进到下一块迎面而来的装甲板，避免 k=1 时每帧 reset 触发冷启动死循环
        const int step_1 = (vyaw_est > 0.0) ? -1 : 1;
        locked_plate_id_ = wrap_plate_id(exiting_plate + step_1, armor_num);
        prev_plate_id_.reset();
        anchor_is_future_ = false;
        shot_seq_++;
      }
      solved_here = true;
    }
  }

  if (boundary_triggered) {
    yaw_res = select_k_via_mpc(
      table, {*locked_plate_id_, prev_plate_id_, anchor_is_future_}, ref_base, target_dist);
    prev_k_ = yaw_res.k_skip;
    if (yaw_res.k_skip <= 1) {
      // 保持当前板锁定，避免每帧重新进入 boundary_triggered
      locked_plate_id_ = closest_now;
      prev_plate_id_.reset();
      anchor_is_future_ = false;
    }
  } else if (!solved_here) {
    yaw_res.k_skip = prev_k_;
    const int anchor_id = locked_plate_id_.value_or(closest_now);
    yaw_res.ref = build_kskip_yaw_ref(
      table, yaw_res.k_skip, {anchor_id, prev_plate_id_, anchor_is_future_}, ref_base);
    solve_yaw_for_ref(yaw_res.ref.yaw_ref, yaw_res.x_yaw, yaw_res.u_yaw, false);
  }

  return yaw_res;
}

Eigen::Matrix<double, 2, HORIZON> Planner::build_pitch_ref(
  const ArmorTrajTable & table, const std::vector<int> & active_plates,
  const std::vector<bool> & in_hold, double bullet_speed) const
{
  Eigen::Matrix<double, 2, HORIZON> pitch_ref;
  pitch_ref.setZero();

  for (int i = 0; i < HORIZON; ++i) {
    const int p = active_plates[i];
    const double d_i = in_hold[i] ? table.center_xyz[i].head<2>().norm() : table.dist[p][i];
    const double z_i = table.z[p][i];
    const auto bullet_traj = tools::Trajectory(bullet_speed, d_i, z_i);
    if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");
    pitch_ref(0, i) = -bullet_traj.pitch - pitch_offset_;
  }
  return pitch_ref;
}

Plan Planner::plan(TrackState target, double bullet_speed)
{
  return plan_at(target, 0.0, bullet_speed);
}

Plan Planner::plan_at(const TrackState & target, double base_dt, double bullet_speed)
{
  double hit_dt = 0.0;
  double target_dist = 0.0;
  if (!solve_hit_dt(target, base_dt, bullet_speed, hit_dt, target_dist, true)) return {false};

  // 解算预测时刻的车体中心弹道瞄准角（抬头为正，与 plan.pitch 同号）
  bool center_valid = false;
  float center_yaw = 0.0f;
  float center_pitch = 0.0f;
  float center_yaw_vel = 0.0f;
  float center_pitch_vel = 0.0f;
  const Eigen::VectorXd x_hit = target.state_at(hit_dt);
  {
    const auto armors_hit = target.armor_xyza(x_hit);
    if (x_hit.size() >= 11 && !armors_hit.empty()) {
      const double cx = x_hit[0];
      const double cy = x_hit[2];
      const double d_center = std::hypot(cx, cy);
      double r_sum = 0.0;
      double z_sum = 0.0;
      for (const auto & xyza : armors_hit) {
        r_sum += std::hypot(xyza[0] - cx, xyza[1] - cy);
        z_sum += xyza[2];
      }
      const double inv_n = 1.0 / static_cast<double>(armors_hit.size());
      const double r_avg = r_sum * inv_n;
      const double z_avg = z_sum * inv_n;
      const double d_impact = d_center - r_avg;
      if (
        std::isfinite(cx) && std::isfinite(cy) && std::isfinite(d_impact) && std::isfinite(z_avg) &&
        d_impact > 0.1) {
        const auto center_traj = tools::Trajectory(bullet_speed, d_impact, z_avg);
        const double cyaw = tools::limit_rad(std::atan2(cy, cx) + yaw_offset_);
        const double cpitch = center_traj.pitch + pitch_offset_;
        const double vx = x_hit[1];
        const double vy = x_hit[3];
        const double d_center2 = cx * cx + cy * cy;
        const double cyaw_vel = (d_center2 > 1e-4) ? ((cx * vy - cy * vx) / d_center2) : 0.0;
        double cpitch_vel = 0.0;
        const double t_prev = std::max(0.0, hit_dt - DT);
        const double t_next = hit_dt + DT;
        const double span = t_next - t_prev;
        if (span > 1e-6) {
          const Eigen::VectorXd x_prev = target.state_at(t_prev);
          const Eigen::VectorXd x_next = target.state_at(t_next);
          if (x_prev.size() >= 6 && x_next.size() >= 6) {
            const double d_prev = std::hypot(x_prev[0], x_prev[2]) - r_avg;
            const double d_next = std::hypot(x_next[0], x_next[2]) - r_avg;
            const double z_prev = z_avg + (x_prev[4] - x_hit[4]);
            const double z_next = z_avg + (x_next[4] - x_hit[4]);
            if (d_prev > 0.1 && d_next > 0.1) {
              const auto traj_prev = tools::Trajectory(bullet_speed, d_prev, z_prev);
              const auto traj_next = tools::Trajectory(bullet_speed, d_next, z_next);
              if (
                !traj_prev.unsolvable && !traj_next.unsolvable && std::isfinite(traj_prev.pitch) &&
                std::isfinite(traj_next.pitch)) {
                cpitch_vel = (traj_next.pitch - traj_prev.pitch) / span;
              }
            }
          }
        }
        if (
          !center_traj.unsolvable && std::isfinite(cyaw) && std::isfinite(cpitch) &&
          std::isfinite(cyaw_vel) && std::isfinite(cpitch_vel)) {
          center_valid = true;
          center_yaw = static_cast<float>(cyaw);
          center_pitch = static_cast<float>(cpitch);
          center_yaw_vel = static_cast<float>(cyaw_vel);
          center_pitch_vel = static_cast<float>(cpitch_vel);
        }
      }
    }
  }

  const ArmorTrajTable table = build_armor_traj_table(target, hit_dt);
  const int armor_num = table.armor_num;
  if (armor_num <= 0) return {false};

  const double vyaw_est = (x_hit.size() > 7) ? x_hit[7] : 0.0;
  w_filt_ = 0.95 * w_filt_ + 0.05 * std::abs(vyaw_est);

  const double ref_base = table.center_azim[HALF_HORIZON];
  const int closest_now = table.closest_id[HALF_HORIZON];

  double yaw0 = 0.0;
  double pitch0 = 0.0;
  try {
    const auto raw_ref = compute_aim(target, x_hit, bullet_speed, nullptr, closest_now);
    yaw0 = raw_ref(0);
    pitch0 = raw_ref(1);
  } catch (const std::exception &) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("WARN", "Unsolvable target {:.2f}", bullet_speed);
#endif
    return {false};
  }

  const KSkipEvalResult yaw_res =
    solve_kskip_yaw(table, vyaw_est, ref_base, closest_now, target_dist);

  Eigen::Matrix<double, 2, HORIZON> pitch_ref;
  try {
    pitch_ref = build_pitch_ref(table, yaw_res.ref.active_plates, yaw_res.ref.in_hold, bullet_speed);
  } catch (const std::exception &) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("WARN", "Unsolvable target {:.2f}", bullet_speed);
#endif
    return {false};
  }

  Eigen::VectorXd x0_p(2);
  x0_p << pitch_ref(0, 0), compute_v0_median(pitch_ref, false);
  tiny_set_x0(pitch_solver_, x0_p);
  pitch_solver_->work->Xref = pitch_ref;
  tiny_solve(pitch_solver_);

  const int committed_id =
    locked_plate_id_.has_value() ? yaw_res.ref.active_plates[HALF_HORIZON] : closest_now;
  double target_yaw = yaw0;
  double target_pitch = pitch0;
  try {
    const auto committed_ref = compute_aim(target, x_hit, bullet_speed, &debug_xyza, committed_id);
    target_yaw = committed_ref(0);
    target_pitch = committed_ref(1);
  } catch (const std::exception &) {
    // 保留 yaw0 / pitch0
  }

  Plan plan;
  plan.control = true;
  plan.yaw0 = yaw0;
  plan.pitch0 = pitch0;
  plan.dist = target_dist;
  plan.fly_time = hit_dt - base_dt;
  plan.hit_dt = hit_dt;
  plan.center_valid = center_valid;
  plan.center_yaw = center_yaw;
  plan.center_pitch = center_pitch;
  plan.center_yaw_vel = center_yaw_vel;
  plan.center_pitch_vel = center_pitch_vel;
  plan.k_skip = yaw_res.k_skip;
  plan.shot_seq = shot_seq_;
  plan.is_lock = yaw_res.ref.lock_mask[HALF_HORIZON];

  plan.target_yaw = static_cast<float>(target_yaw);
  plan.target_pitch = static_cast<float>(target_pitch);

  plan.yaw = static_cast<float>(tools::limit_rad(yaw_res.x_yaw(0, HALF_HORIZON) + ref_base));
  plan.yaw_vel = static_cast<float>(yaw_res.x_yaw(1, HALF_HORIZON));
  plan.yaw_acc = static_cast<float>(yaw_res.u_yaw(0, HALF_HORIZON));

  plan.pitch = static_cast<float>(-pitch_solver_->work->x(0, HALF_HORIZON));
  plan.pitch_vel = static_cast<float>(pitch_solver_->work->x(1, HALF_HORIZON));
  plan.pitch_acc = static_cast<float>(pitch_solver_->work->u(0, HALF_HORIZON));

  plan.interp_count = std::min(Plan::kInterpSteps, HORIZON - HALF_HORIZON);
  for (int j = 0; j < plan.interp_count; ++j) {
    const int idx = HALF_HORIZON + j;
    const int u_idx = std::min(idx, HORIZON - 2);
    plan.traj_yaw[j] = static_cast<float>(tools::limit_rad(yaw_res.x_yaw(0, idx) + ref_base));
    plan.traj_yaw_vel[j] = static_cast<float>(yaw_res.x_yaw(1, idx));
    plan.traj_yaw_acc[j] = static_cast<float>(yaw_res.u_yaw(0, u_idx));
    plan.traj_pitch[j] = static_cast<float>(-pitch_solver_->work->x(0, idx));
    plan.traj_pitch_vel[j] = static_cast<float>(pitch_solver_->work->x(1, idx));
    plan.traj_pitch_acc[j] = static_cast<float>(pitch_solver_->work->u(0, u_idx));
  }

  if (!SP_CHECK_FINITE(plan.yaw, "plan: yaw")) return {false};
  if (!SP_CHECK_FINITE(plan.pitch, "plan: pitch")) return {false};
  if (!SP_CHECK_FINITE(plan.yaw_vel, "plan: yaw_vel")) return {false};
  if (!SP_CHECK_FINITE(plan.pitch_vel, "plan: pitch_vel")) return {false};

  plan.fire_mpc =
    std::hypot(
      yaw_res.ref.yaw_ref(0, HALF_HORIZON + kShootOffset) -
        yaw_res.x_yaw(0, HALF_HORIZON + kShootOffset),
      pitch_ref(0, HALF_HORIZON + kShootOffset) -
        pitch_solver_->work->x(0, HALF_HORIZON + kShootOffset)) < fire_thresh(plan.dist);
  plan.fire = plan.is_lock && plan.fire_mpc;

  return plan;
}

Plan Planner::plan_now(const TrackState & target, double bullet_speed)
{
  double target_age = 0.0;
  double delay_time = 0.0;
  const double base_dt = compute_base_dt(target, &target_age, &delay_time);
  Plan plan = plan_at(target, base_dt, bullet_speed);
  plan.target_age = target_age;
  plan.delay_time = delay_time;
  return plan;
}

Plan Planner::plan(std::optional<TrackState> target, double bullet_speed)
{
  if (!target.has_value()) {
    reset_k_skip();
    return {false};
  }
  return plan_now(*target, bullet_speed);
}

Plan Planner::interpolate_plan(const Plan & base, double dt_since_mpc)
{
  Plan out = base;
  if (
    !base.control || base.interp_count < 2 || !std::isfinite(dt_since_mpc) ||
    dt_since_mpc <= 0.0) {
    return out;
  }

  const double s =
    std::clamp(dt_since_mpc / DT, 0.0, static_cast<double>(base.interp_count - 1));
  const int i0 = std::min(static_cast<int>(std::floor(s)), base.interp_count - 2);
  const int i1 = i0 + 1;
  const double frac = s - static_cast<double>(i0);

  const double y0 = static_cast<double>(base.traj_yaw[i0]);
  const double y1 = static_cast<double>(base.traj_yaw[i1]);
  out.yaw = static_cast<float>(tools::limit_rad(y0 + frac * tools::limit_rad(y1 - y0)));
  out.yaw_vel = static_cast<float>(
    static_cast<double>(base.traj_yaw_vel[i0]) +
    frac * (static_cast<double>(base.traj_yaw_vel[i1]) -
            static_cast<double>(base.traj_yaw_vel[i0])));
  out.yaw_acc = base.traj_yaw_acc[i0];

  out.pitch = static_cast<float>(
    static_cast<double>(base.traj_pitch[i0]) +
    frac *
      (static_cast<double>(base.traj_pitch[i1]) - static_cast<double>(base.traj_pitch[i0])));
  out.pitch_vel = static_cast<float>(
    static_cast<double>(base.traj_pitch_vel[i0]) +
    frac * (static_cast<double>(base.traj_pitch_vel[i1]) -
            static_cast<double>(base.traj_pitch_vel[i0])));
  out.pitch_acc = base.traj_pitch_acc[i0];
  return out;
}

std::optional<AimSample> Planner::plan_aim_now(const TrackState & target, double bullet_speed) const
{
  return plan_aim_at(target, compute_base_dt(target), bullet_speed);
}

std::optional<AimSample> Planner::plan_aim_at(
  const TrackState & target, double base_dt, double bullet_speed) const
{
  double hit_dt = 0.0;
  double target_dist = 0.0;
  if (!solve_hit_dt(target, base_dt, bullet_speed, hit_dt, target_dist, false)) {
    return std::nullopt;
  }
  try {
    const std::optional<int> plate_id =
      (k_skip_enabled_ && locked_plate_id_.has_value()) ? locked_plate_id_ : std::nullopt;
    double aimed_dist = target_dist;
    const auto aim_ref =
      compute_aim(target, target.state_at(hit_dt), bullet_speed, nullptr, plate_id, &aimed_dist);
    const double yaw0 = aim_ref(0);
    const double pitch0 = aim_ref(1);
    if (!std::isfinite(yaw0) || !std::isfinite(pitch0) || !std::isfinite(aimed_dist)) {
      return std::nullopt;
    }
    return AimSample{yaw0, pitch0, aimed_dist};
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

std::optional<double> Planner::plan_yaw0(const TrackState & target, double bullet_speed) const
{
  const auto sample = plan_aim_now(target, bullet_speed);
  return sample ? std::optional<double>(sample->yaw0) : std::nullopt;
}

std::optional<double> Planner::plan_yaw0_at(
  const TrackState & target, double base_dt, double bullet_speed) const
{
  const auto sample = plan_aim_at(target, base_dt, bullet_speed);
  return sample ? std::optional<double>(sample->yaw0) : std::nullopt;
}

void Planner::setup_yaw_solver(const PlannerParams & params)
{
  const double max_yaw_acc = params.max_yaw_acc;
  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(params.Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(params.R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = kYawWarmMaxIter;
}

void Planner::setup_pitch_solver(const PlannerParams & params)
{
  const double max_pitch_acc = params.max_pitch_acc;
  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(params.Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(params.R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = kPitchMaxIter;
}

Eigen::Matrix<double, 2, 1> Planner::compute_aim(
  const TrackState & target, const Eigen::VectorXd & x, double bullet_speed,
  Eigen::Vector4d * out_xyza, std::optional<int> plate_id, double * out_dist) const
{
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  double min_dist = 1e10;

  const auto armors = target.armor_xyza(x);
  if (plate_id.has_value() && *plate_id >= 0 && *plate_id < static_cast<int>(armors.size())) {
    const auto & xyza = armors[*plate_id];
    min_dist = xyza.head<2>().norm();
    xyz = xyza.head<3>();
    yaw = xyza[3];
  } else {
    for (const auto & xyza : armors) {
      const double dist = xyza.head<2>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        xyz = xyza.head<3>();
        yaw = xyza[3];
      }
    }
  }
  if (out_xyza != nullptr) {
    *out_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);
  }
  if (out_dist != nullptr) {
    *out_dist = min_dist;
  }

  const double azim = std::atan2(xyz.y(), xyz.x());
  const auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

}  // namespace auto_aim
