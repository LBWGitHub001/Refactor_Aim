#include "methods/pixel_auto_aim/multi_tracker.hpp"

#include <cmath>
#include <limits>
#include <map>

#include "tools/math_tools.hpp"

namespace pixel_auto_aim
{

void PixelMultiTracker::reset()
{
  tracks_.clear();
  locked_name_.reset();
}

const PixelRobotModel * PixelMultiTracker::model(auto_aim::ArmorName name) const
{
  const auto it = tracks_.find(name);
  if (it == tracks_.end()) return nullptr;
  return &it->second.model;
}

StepResult PixelMultiTracker::step(
  const std::vector<PixelArmor2d> & armors, const std::vector<PixelLightbar2d> & extra_lightbars,
  std::chrono::steady_clock::time_point timestamp, const PixelCameraModel & cam,
  bool lock_target_intent)
{
  StepResult res;

  // 1. 超时清理
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    const double idle_s = tools::delta_time(timestamp, it->second.last_seen_stamp);
    if (idle_s > config_.timeout_seconds) {
      if (locked_name_ && *locked_name_ == it->first) {
        locked_name_.reset();
      }
      it = tracks_.erase(it);
    } else {
      ++it;
    }
  }

  // 2. 按兵种分组本帧观测
  std::map<auto_aim::ArmorName, std::vector<PixelArmor2d>> grouped_armors;
  std::map<auto_aim::ArmorName, std::vector<PixelLightbar2d>> grouped_bars;
  for (const auto & a : armors) {
    if (a.name == auto_aim::ArmorName::not_armor) continue;
    grouped_armors[a.name].push_back(a);
  }
  for (const auto & lb : extra_lightbars) {
    if (lb.name == auto_aim::ArmorName::not_armor) continue;
    grouped_bars[lb.name].push_back(lb);
  }

  // 3. 预测并更新已有轨迹
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    const double dt = tools::delta_time(timestamp, it->second.last_stamp);
    if (dt < 0.0 || dt > config_.max_dt_seconds) {
      if (locked_name_ && *locked_name_ == it->first) {
        locked_name_.reset();
      }
      it = tracks_.erase(it);
      continue;
    }

    it->second.model.predict(dt, cam);
    it->second.last_stamp = timestamp;

    const auto a_it = grouped_armors.find(it->first);
    const auto b_it = grouped_bars.find(it->first);
    const bool has_obs = (a_it != grouped_armors.end()) || (b_it != grouped_bars.end());
    if (has_obs) {
      const std::vector<PixelArmor2d> empty_a;
      const std::vector<PixelLightbar2d> empty_b;
      const auto & cur_a = (a_it != grouped_armors.end()) ? a_it->second : empty_a;
      const auto & cur_b = (b_it != grouped_bars.end()) ? b_it->second : empty_b;
      const bool ok = it->second.model.correct(cur_a, cur_b, cam);
      if (ok) {
        it->second.last_seen_stamp = timestamp;
        it->second.missed_frames = 0;
      } else {
        ++it->second.missed_frames;
      }
    } else {
      ++it->second.missed_frames;
    }

    if (it->second.model.diverged()) {
      if (locked_name_ && *locked_name_ == it->first) {
        locked_name_.reset();
      }
      it = tracks_.erase(it);
    } else {
      ++it;
    }
  }

  // 4. 为新出现的兵种建轨
  for (const auto & [name, obs_list] : grouped_armors) {
    if (tracks_.find(name) != tracks_.end()) continue;
    if (obs_list.empty()) continue;

    TrackEntry entry;
    entry.model.configure(name, obs_list.front().type, obs_list.front().priority, config_.robot);
    if (entry.model.init(obs_list, cam)) {
      entry.last_stamp = timestamp;
      entry.last_seen_stamp = timestamp;
      entry.missed_frames = 0;
      tracks_.emplace(name, std::move(entry));
    }
  }

  // 5. 目标选择
  auto cam_axis_angle = [&cam](const PixelRobotModel & m) {
    const Eigen::Vector3d p_c =
      cam.R_world2camera() *
      (Eigen::Vector3d(m.x_vec()[0], m.x_vec()[1], m.x_vec()[2]) - cam.camera_position_world());
    const double norm = p_c.norm();
    if (norm <= 1e-6 || p_c.z() <= 0.0) return M_PI;
    return std::acos(std::clamp(p_c.z() / norm, -1.0, 1.0));
  };

  const TrackEntry * chosen = nullptr;
  auto_aim::ArmorName chosen_name = auto_aim::ArmorName::not_armor;

  if (lock_target_intent && locked_name_) {
    const auto it = tracks_.find(*locked_name_);
    if (it != tracks_.end() && it->second.model.converged()) {
      chosen = &it->second;
      chosen_name = it->first;
    } else {
      locked_name_.reset();
    }
  }

  if (!chosen) {
    auto_aim::ArmorPriority best_prio = auto_aim::ArmorPriority::fifth;
    double best_angle = std::numeric_limits<double>::infinity();
    for (const auto & [name, entry] : tracks_) {
      if (!entry.model.converged()) continue;
      const auto prio = entry.model.priority();
      const double ang = cam_axis_angle(entry.model);
      if (
        !chosen || static_cast<int>(prio) < static_cast<int>(best_prio) ||
        (prio == best_prio && ang < best_angle)) {
        chosen = &entry;
        chosen_name = name;
        best_prio = prio;
        best_angle = ang;
      }
    }
  }

  if (chosen) {
    if (lock_target_intent) {
      locked_name_ = chosen_name;
    } else {
      locked_name_.reset();
    }
    res.selected_name = chosen_name;
    res.target = chosen->model.to_track_state(timestamp);
    res.debug = chosen->model.debug();
  } else {
    if (!lock_target_intent) locked_name_.reset();
    for (const auto & [_, entry] : tracks_) {
      res.debug.rejected_lightbars += entry.model.debug().rejected_lightbars;
      res.debug.last_max_nis = std::max(res.debug.last_max_nis, entry.model.debug().last_max_nis);
    }
  }

  return res;
}

}  // namespace pixel_auto_aim
