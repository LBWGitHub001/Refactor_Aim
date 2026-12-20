#include "methods/tracker/tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <omniscope/omniscope.hpp>
#include <tuple>

#include "methods/target/target.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const TrackParams & params, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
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

std::list<TrackState> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
  std::optional<io::ChassisState> cs)
{
  ego_acc_.reset();
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  } else {
    found = update_target(armors, cs, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    omniscope::log("DEBUG", "[Tracker] TrackState diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    omniscope::log("DEBUG", "[TrackState] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  last_armor_name_ = target_.name;
  std::list<TrackState> targets = {target_};
  return targets;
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
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    omniscope::log("DEBUG", "auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    omniscope::log("DEBUG", "omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, cs, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    omniscope::log("DEBUG", "[Tracker] TrackState diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<TrackState> targets = {target_};

  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);

  const RobotConfig * cfg;
  if (armor.name == ArmorName::outpost)
    cfg = &outpost_cfg_;
  else if (armor.name == ArmorName::base)
    cfg = &base_cfg_;
  else
    cfg = &normal_cfg_;

  target_ = TrackState(armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_);
  if (armor.name == ArmorName::outpost) {
    target_.set_outpost_anchor_params(
      ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
      ekf_params_.outpost_anchor_sigma_gate);
  }

  return true;
}

std::optional<Eigen::Vector2d> Tracker::world_acc(
  const io::ChassisState & cs, const Eigen::Matrix3d & rotation)
{
  // 下位机已取负。先旋转完整三轴，保留俯仰和横滚产生的水平投影。
  const Eigen::Vector3d world = rotation * Eigen::Vector3d(cs.acc_x, cs.acc_y, cs.acc_z);
  if (!world.allFinite()) return std::nullopt;
  return world.head<2>();
}

bool Tracker::update_target(
  std::list<Armor> & armors, std::optional<io::ChassisState> cs,
  std::chrono::steady_clock::time_point t)
{
  if (cs && ekf_params_.enable_ego_acc) ego_acc_ = world_acc(*cs, solver_.R_gimbal2world());
  target_.predict(t, ego_acc_);

  const ArmorIdentity identity{target_.name, target_.armor_type};
  bool corrected = false;
  for (auto & armor : armors) {
    if (!identity.matches(armor)) continue;
    solver_.solve(armor);
    if (const auto id = Target::associate(armor, target_.armor_xyza_list())) {
      target_.update(armor, *id);
      corrected = true;
    }
  }
  return corrected;
}

}  // namespace auto_aim