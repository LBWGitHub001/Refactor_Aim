#include "tracker.hpp"

#include <numeric>

#include <omniscope/omniscope.hpp>
#include <opencv2/opencv.hpp>

#include "tools/math_tools.hpp"

namespace auto_aim
{

Tracker::RobotConfig Tracker::to_cfg(const RobotParams & src)
{
  RobotConfig cfg;
  cfg.radius = src.radius;
  cfg.armor_num = src.armor_num;
  cfg.p0 = Eigen::Map<const Eigen::VectorXd>(src.p0.data(), static_cast<int>(src.p0.size()));
  return cfg;
}

Tracker::Tracker(const TrackParams & params)
: solver_(params),
  enemy_color_(params.enemy_color),
  min_detect_count_(params.min_detect_count),
  max_temp_lost_count_(params.max_temp_lost_count),
  detect_count_(0),
  temp_lost_count_(0),
  outpost_max_temp_lost_count_(params.outpost_max_temp_lost_count),
  normal_temp_lost_count_(params.max_temp_lost_count),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  ekf_params_(params.ekf),
  outpost_cfg_(to_cfg(params.outpost)),
  base_cfg_(to_cfg(params.base)),
  normal_cfg_(to_cfg(params.normal)),
  last_armor_name_(ArmorName::not_armor)
{}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, const Eigen::Quaterniond & q)
{
  solver_.set_R_gimbal2world(q);

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  if (state_ != "lost" && dt > 0.1) {
    omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  armors.remove_if([&](const Armor & a) { return a.color != enemy_color_; });

  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found = false;
  if (state_ == "lost") {
    found = set_target(armors, t);
  } else {
    found = update_target(armors, t);
  }

  state_machine(found);

  if (state_ != "lost" && target_.diverged()) {
    omniscope::log("DEBUG", "[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    omniscope::log("DEBUG", "[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") {
    return {};
  }

  last_armor_name_ = target_.name;
  return {target_};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) {
      return;
    }
    state_ = "detecting";
    detect_count_ = 1;
  } else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) {
        state_ = "tracking";
      }
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  } else if (state_ == "tracking") {
    if (found) {
      return;
    }
    temp_lost_count_ = 1;
    state_ = "temp_lost";
  } else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) {
        state_ = "lost";
      }
    }
  } else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost) {
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      } else {
        max_temp_lost_count_ = normal_temp_lost_count_;
      }
      if (temp_lost_count_ > max_temp_lost_count_) {
        state_ = "lost";
      }
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) {
    return false;
  }

  auto & armor = armors.front();
  solver_.solve(armor);

  const RobotConfig * cfg = &normal_cfg_;
  if (armor.name == ArmorName::outpost) {
    cfg = &outpost_cfg_;
  } else if (armor.name == ArmorName::base) {
    cfg = &base_cfg_;
  }

  target_ = Target(armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_);
  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  int found_count = 0;
  double min_x = 1e10;
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) {
      continue;
    }
    found_count++;
    min_x = armor.center.x < min_x ? armor.center.x : min_x;
  }
  (void)min_x;

  if (found_count == 0) {
    return false;
  }

  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) {
      continue;
    }
    solver_.solve(armor);
    target_.update(armor);
  }

  return true;
}

}  // namespace auto_aim
