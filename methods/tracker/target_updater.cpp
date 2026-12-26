#include "methods/tracker/target_updater.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace auto_aim
{

bool TargetUpdater::is_solved_valid(const Armor & a)
{
  return a.ypd_in_world.allFinite() && a.xyz_in_world.allFinite() &&
         std::isfinite(a.ypr_in_world[0]) && a.ypd_in_world[2] > 0.05;
}

std::optional<Eigen::Vector2d> TargetUpdater::world_acc(
  const io::ChassisState & cs, const Eigen::Matrix3d & rotation)
{
  const Eigen::Vector3d world = rotation * Eigen::Vector3d(cs.acc_x, cs.acc_y, cs.acc_z);
  if (!world.allFinite()) return std::nullopt;
  return world.head<2>();
}

TargetUpdater::TargetUpdater(const TrackParams & params, Solver & solver) : solver_{solver}
{
  apply_params(params);
}

void TargetUpdater::apply_params(const TrackParams & params)
{
  ekf_params_ = params.ekf;
  const auto robot = [](const RobotParams & cfg) -> RobotConfig {
    return {
      cfg.radius, cfg.armor_num, Eigen::Map<const Eigen::VectorXd>(cfg.p0.data(), cfg.p0.size())};
  };
  outpost_cfg_ = robot(params.outpost);
  base_cfg_ = robot(params.base);
  normal_cfg_ = robot(params.normal);
}

void TargetUpdater::clear_fallback()
{
  fallback_cand_name_ = ArmorName::not_armor;
  fallback_name_streak_ = 0;
}

void TargetUpdater::reset()
{
  clear_fallback();
  primary_hit_count_ = 0;
  ego_acc_.reset();
}

int TargetUpdater::armor_num_for(ArmorName name) const
{
  if (name == ArmorName::outpost) return outpost_cfg_.armor_num;
  if (name == ArmorName::base) return base_cfg_.armor_num;
  return normal_cfg_.armor_num;
}

bool TargetUpdater::acquire(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, double omega_yaw,
  double omega_pitch, TrackState & target, bool presolved)
{
  if (armors.empty()) return false;

  Armor * valid_armor = nullptr;
  for (auto & armor : armors) {
    if (!presolved) solver_.refine_pose_ba(armor);
    if (is_solved_valid(armor)) {
      valid_armor = &armor;
      break;
    }
  }
  if (valid_armor == nullptr) return false;

  const RobotConfig * cfg = &normal_cfg_;
  if (valid_armor->name == ArmorName::outpost) {
    cfg = &outpost_cfg_;
  } else if (valid_armor->name == ArmorName::base) {
    cfg = &base_cfg_;
  }

  target = TrackState(*valid_armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_);
  target.set_outpost_anchor_params(
    ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
    ekf_params_.outpost_anchor_sigma_gate);
  target.set_gimbal_omega(omega_yaw, omega_pitch);
  primary_hit_count_ = 0;
  clear_fallback();
  return true;
}

bool TargetUpdater::update(
  std::list<Armor> & armors, const std::optional<io::ChassisState> & cs,
  std::chrono::steady_clock::time_point t, double omega_yaw, double omega_pitch,
  TrackState & target, bool presolved)
{
  ego_acc_.reset();
  if (cs && ekf_params_.enable_ego_acc) {
    ego_acc_ = world_acc(*cs, solver_.R_gimbal2world());
  }
  target.predict(t, ego_acc_);
  target.set_gimbal_omega(omega_yaw, omega_pitch);

  if (armors.empty()) {
    clear_fallback();
    return false;
  }

  std::vector<const Armor *> primary_batch;
  primary_batch.reserve(armors.size());
  for (auto & armor : armors) {
    if (armor.name != target.name || armor.type != target.armor_type) continue;
    if (!presolved) solver_.refine_pose_ba(armor);
    if (is_solved_valid(armor)) primary_batch.push_back(&armor);
  }

  if (!primary_batch.empty()) {
    if (target.update(primary_batch, false)) {
      primary_hit_count_++;
      clear_fallback();
      return true;
    }
  }

  const bool target_is_static_struct =
    (target.name == ArmorName::outpost || target.name == ArmorName::base);

  std::vector<const Armor *> fallback_batch;
  fallback_batch.reserve(armors.size());
  for (auto & armor : armors) {
    if (armor.name == target.name && armor.type == target.armor_type) continue;
    if (armor.type != target.armor_type) continue;
    if (armor.name == ArmorName::not_armor) continue;
    const bool cand_is_static_struct =
      (armor.name == ArmorName::outpost || armor.name == ArmorName::base);
    if (cand_is_static_struct != target_is_static_struct) continue;

    if (!presolved) solver_.refine_pose_ba(armor);
    if (is_solved_valid(armor)) fallback_batch.push_back(&armor);
  }

  std::vector<TrackState::MatchedArmor> matched;
  if (fallback_batch.empty() || !target.update(fallback_batch, true, &matched)) {
    clear_fallback();
    return false;
  }

  if (!target_is_static_struct) {
    bool uniform_normal = !matched.empty();
    ArmorName cand_name = ArmorName::not_armor;
    ArmorPriority cand_priority = target.priority;
    for (const auto & m : matched) {
      const Armor * a = m.armor;
      if (a == nullptr || a->name == target.name || a->confidence < 0.85) {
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
          ARMOR_NAMES[static_cast<int>(target.name)],
          ARMOR_NAMES[static_cast<int>(fallback_cand_name_)], fallback_name_streak_);
#endif
        target.name = fallback_cand_name_;
        target.priority = cand_priority;
        primary_hit_count_ = std::max(primary_hit_count_, 4);
        clear_fallback();
      }
    } else {
      clear_fallback();
    }
  }

  return true;
}

}  // namespace auto_aim
