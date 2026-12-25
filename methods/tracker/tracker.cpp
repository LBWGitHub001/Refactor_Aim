#include "methods/tracker/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <tuple>
#include <vector>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

#include "methods/target/target.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{

bool is_solved_valid(const Armor & a)
{
  return a.ypd_in_world.allFinite() && a.xyz_in_world.allFinite() &&
         std::isfinite(a.ypr_in_world[0]) && a.ypd_in_world[2] > 0.05;
}

}  // namespace

Tracker::Tracker(const TrackParams & params, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  apply_params(params);
}

void Tracker::apply_params(const TrackParams & params)
{
  min_detect_count_ = params.min_detect_count;
  max_temp_lost_count_ = params.max_temp_lost_count;
  outpost_max_temp_lost_count_ = params.outpost_max_temp_lost_count;
  normal_temp_lost_count_ = max_temp_lost_count_;
  ekf_params_ = params.ekf;
  const auto robot = [](const RobotParams & cfg) -> RobotConfig {
    return {
      cfg.radius, cfg.armor_num, Eigen::Map<const Eigen::VectorXd>(cfg.p0.data(), cfg.p0.size())};
  };
  outpost_cfg_ = robot(params.outpost);
  base_cfg_ = robot(params.base);
  normal_cfg_ = robot(params.normal);
  target_.set_outpost_anchor_params(
    ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
    ekf_params_.outpost_anchor_sigma_gate);
}

std::string Tracker::state() const { return state_; }

int Tracker::armor_num_for(ArmorName name) const
{
  if (name == ArmorName::outpost) return outpost_cfg_.armor_num;
  if (name == ArmorName::base) return base_cfg_.armor_num;
  return normal_cfg_.armor_num;
}

void Tracker::clear_fallback_cand()
{
  fallback_cand_name_ = ArmorName::not_armor;
  fallback_name_streak_ = 0;
}

void Tracker::reset_track_state()
{
  state_ = "lost";
  pre_state_ = "lost";
  detect_count_ = 0;
  detect_miss_count_ = 0;
  temp_lost_count_ = 0;
  primary_hit_count_ = 0;
  clear_fallback_cand();
}

std::list<TrackState> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
  std::optional<io::ChassisState> cs)
{
  return track_impl(armors, t, cs, false);
}

std::list<TrackState> Tracker::track_presolved(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
  std::optional<io::ChassisState> cs)
{
  return track_impl(armors, t, cs, true);
}

std::list<TrackState> Tracker::track_impl(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
  std::optional<io::ChassisState> cs, bool presolved)
{
  ego_acc_.reset();
  const double dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;
  update_gimbal_omega(t);

  if (state_ != "lost" && dt > 0.1) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
#endif
    reset_track_state();
  }

  bool found = false;
  if (state_ == "lost") {
    found = set_target(armors, t, presolved);
  } else {
    found = update_target(armors, cs, t, presolved);
  }

  state_machine(found);

  if (state_ != "lost" && target_.diverged()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("DEBUG", "[Tracker] TrackState diverged!");
#endif
    reset_track_state();
    return {};
  }

  if (state_ != "lost" && target_.bad_converge()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("DEBUG", "[TrackState] Bad Converge Found!");
#endif
    reset_track_state();
    return {};
  }

  if (state_ == "lost") return {};

  last_armor_name_ = target_.name;
  return {target_};
}

std::list<TrackState> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
  io::ReferenceState & reference_state, std::optional<io::ChassisState> cs)
{
  if (reference_state.right_down) Target::lock(armors, last_armor_name_);
  return track(armors, t, cs);
}

std::tuple<omniperception::DetectionResult, std::list<TrackState>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, std::optional<io::ChassisState> cs)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  ego_acc_.reset();
  const double dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;
  update_gimbal_omega(t);

  if (state_ != "lost" && dt > 0.1) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
#endif
    reset_track_state();
  }

  bool found = false;
  if (state_ == "lost") {
    found = set_target(armors, t, false);
  } else if (
    state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t, false);
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("DEBUG", "auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
#endif
  } else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    temp_lost_count_ = 0;
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("DEBUG", "omniperception find higher priority target");
#endif
  } else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  } else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t, false);
  } else {
    found = update_target(armors, cs, t, false);
  }

  pre_state_ = state_;
  state_machine(found);

  if (state_ != "lost" && target_.diverged()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("DEBUG", "[Tracker] TrackState diverged!");
#endif
    reset_track_state();
    return {switch_target, {}};
  }

  if (state_ != "lost" && target_.bad_converge()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::log("DEBUG", "[TrackState] Bad Converge Found!");
#endif
    reset_track_state();
    return {switch_target, {}};
  }

  if (state_ == "lost") return {switch_target, {}};

  last_armor_name_ = target_.name;
  return {switch_target, {target_}};
}

void Tracker::update_gimbal_omega(std::chrono::steady_clock::time_point t)
{
  const Eigen::Matrix3d R_curr = solver_.R_gimbal2world();
  if (!has_last_gimbal_R_) {
    last_R_gimbal2world_ = R_curr;
    last_gimbal_t_ = t;
    has_last_gimbal_R_ = true;
    gimbal_omega_yaw_ = 0.0;
    gimbal_omega_pitch_ = 0.0;
    return;
  }

  const double dt = tools::delta_time(t, last_gimbal_t_);
  last_gimbal_t_ = t;
  if (dt <= 1e-4 || dt > 0.1) {
    last_R_gimbal2world_ = R_curr;
    gimbal_omega_yaw_ = 0.0;
    gimbal_omega_pitch_ = 0.0;
    return;
  }

  const Eigen::Matrix3d dR = last_R_gimbal2world_.transpose() * R_curr;
  last_R_gimbal2world_ = R_curr;
  const Eigen::AngleAxisd aa(dR);
  double wy = 0.0;
  double wp = 0.0;
  if (std::isfinite(aa.angle()) && aa.angle() >= 1e-9) {
    const Eigen::Vector3d w = aa.axis() * (aa.angle() / dt);
    wy = std::min(12.0, std::abs(w.z()));
    wp = std::min(12.0, std::abs(w.y()));
  }
  gimbal_omega_yaw_ = std::max(wy, 0.5 * gimbal_omega_yaw_);
  gimbal_omega_pitch_ = std::max(wp, 0.5 * gimbal_omega_pitch_);
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;
    state_ = "detecting";
    detect_count_ = 1;
    detect_miss_count_ = 0;
  } else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      detect_miss_count_ = 0;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_miss_count_++;
      if (detect_miss_count_ > 1) {
        detect_count_ = 0;
        detect_miss_count_ = 0;
        clear_fallback_cand();
        state_ = "lost";
      }
    }
  } else if (state_ == "tracking") {
    if (found) return;
    temp_lost_count_ = 1;
    state_ = "temp_lost";
  } else if (state_ == "switching") {
    if (found) {
      detect_count_ = 0;
      detect_miss_count_ = 0;
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) {
        reset_track_state();
      }
    }
  } else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) {
        clear_fallback_cand();
        state_ = "lost";
      }
    }
  }
}

bool Tracker::set_target(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool presolved)
{
  if (armors.empty()) return false;

  Armor * valid_armor = nullptr;
  for (auto & armor : armors) {
    if (!presolved) solver_.solve(armor);
    if (is_solved_valid(armor)) {
      valid_armor = &armor;
      break;
    }
  }
  if (valid_armor == nullptr) return false;

  const RobotConfig * cfg;
  if (valid_armor->name == ArmorName::outpost)
    cfg = &outpost_cfg_;
  else if (valid_armor->name == ArmorName::base)
    cfg = &base_cfg_;
  else
    cfg = &normal_cfg_;

  target_ = TrackState(*valid_armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_);
  target_.set_outpost_anchor_params(
    ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
    ekf_params_.outpost_anchor_sigma_gate);
  target_.set_gimbal_omega(gimbal_omega_yaw_, gimbal_omega_pitch_);
  primary_hit_count_ = 0;
  clear_fallback_cand();

  return true;
}

std::optional<Eigen::Vector2d> Tracker::world_acc(
  const io::ChassisState & cs, const Eigen::Matrix3d & rotation)
{
  const Eigen::Vector3d world = rotation * Eigen::Vector3d(cs.acc_x, cs.acc_y, cs.acc_z);
  if (!world.allFinite()) return std::nullopt;
  return world.head<2>();
}

bool Tracker::update_target(
  std::list<Armor> & armors, std::optional<io::ChassisState> cs,
  std::chrono::steady_clock::time_point t, bool presolved)
{
  if (cs && ekf_params_.enable_ego_acc) ego_acc_ = world_acc(*cs, solver_.R_gimbal2world());
  target_.predict(t, ego_acc_);
  target_.set_gimbal_omega(gimbal_omega_yaw_, gimbal_omega_pitch_);

  if (armors.empty()) {
    clear_fallback_cand();
    return false;
  }

  std::vector<const Armor *> primary_batch;
  primary_batch.reserve(armors.size());
  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    if (!presolved) solver_.solve(armor);
    if (is_solved_valid(armor)) primary_batch.push_back(&armor);
  }

  if (!primary_batch.empty()) {
    if (target_.update(primary_batch, false)) {
      primary_hit_count_++;
      clear_fallback_cand();
      return true;
    }
  }

  const bool target_is_static_struct =
    (target_.name == ArmorName::outpost || target_.name == ArmorName::base);

  std::vector<const Armor *> fallback_batch;
  fallback_batch.reserve(armors.size());
  for (auto & armor : armors) {
    if (armor.name == target_.name && armor.type == target_.armor_type) continue;
    if (armor.type != target_.armor_type) continue;
    if (armor.name == ArmorName::not_armor) continue;
    const bool cand_is_static_struct =
      (armor.name == ArmorName::outpost || armor.name == ArmorName::base);
    if (cand_is_static_struct != target_is_static_struct) continue;

    if (!presolved) solver_.solve(armor);
    if (is_solved_valid(armor)) fallback_batch.push_back(&armor);
  }

  std::vector<TrackState::MatchedArmor> matched;
  if (fallback_batch.empty() || !target_.update(fallback_batch, true, &matched)) {
    clear_fallback_cand();
    return false;
  }

  if (!target_is_static_struct) {
    bool uniform_normal = !matched.empty();
    ArmorName cand_name = ArmorName::not_armor;
    ArmorPriority cand_priority = target_.priority;
    for (const auto & m : matched) {
      const Armor * a = m.armor;
      if (a == nullptr || a->name == target_.name || a->confidence < 0.85) {
        uniform_normal = false;
        break;
      }
      if (cand_name == ArmorName::not_armor) {
        cand_name = a->name;
        cand_priority = a->priority;
      } else if (a->name != cand_name) {
        uniform_normal = false;
        break;
      }
    }

    if (uniform_normal && cand_name != ArmorName::not_armor) {
      if (cand_name == fallback_cand_name_) {
        fallback_name_streak_++;
      } else {
        fallback_cand_name_ = cand_name;
        fallback_name_streak_ = 1;
      }

      const int required_streak = (primary_hit_count_ <= 3) ? 10 : 40;
      if (fallback_name_streak_ >= required_streak) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
        omniscope::log(
          "INFO", "[Tracker] Auto-corrected target name: {} -> {} (streak={})",
          ARMOR_NAMES[static_cast<int>(target_.name)],
          ARMOR_NAMES[static_cast<int>(fallback_cand_name_)], fallback_name_streak_);
#endif
        target_.name = fallback_cand_name_;
        target_.priority = cand_priority;
        primary_hit_count_ = std::max(primary_hit_count_, 4);
        clear_fallback_cand();
      }
    } else {
      clear_fallback_cand();
    }
  }

  return true;
}

}  // namespace auto_aim
