#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

#include "methods/armor.hpp"
#include "methods/params/track_params.hpp"
#include "methods/target/target.hpp"
#include "methods/tracker/solver/solver.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/armor_tracker/fsm_state.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

struct ArmorTracker;

/// 跟踪求解与状态机均直接平铺于本过程内，避免额外 Tracker 封装层。
struct ArmorTrackingProcess : tact::Process<ArmorTracker>
{
  using Base = tact::Process<ArmorTracker>;

  struct RobotConfig
  {
    double radius = 0.2;
    int armor_num = 4;
    Eigen::VectorXd p0;
  };

  std::unique_ptr<auto_aim::Solver> solver;
  SerialSamples samples;
  tact::LocalRW<TrackerFsmState, "TrackerState"> fsm_state;
  tact::ParamReader params;
  auto_aim::TrackParams track_params;
  std::uint64_t generation = ~std::uint64_t{0};

  int min_detect_count_ = 0;
  int max_temp_lost_count_ = 0;
  int normal_temp_lost_count_ = 0;
  int outpost_max_temp_lost_count_ = 0;
  int detect_count_ = 0;
  int detect_miss_count_ = 0;
  int temp_lost_count_ = 0;
  std::string state_ = "lost";
  auto_aim::TrackState target_;
  std::chrono::steady_clock::time_point last_timestamp_{std::chrono::steady_clock::now()};
  std::optional<Eigen::Vector2d> ego_acc_;
  std::optional<auto_aim::ArmorName> last_armor_name_;

  RobotConfig outpost_cfg_{};
  RobotConfig base_cfg_{};
  RobotConfig normal_cfg_{};

  Eigen::Matrix3d last_R_gimbal2world_ = Eigen::Matrix3d::Identity();
  std::chrono::steady_clock::time_point last_gimbal_t_{};
  bool has_last_gimbal_R_ = false;
  double gimbal_omega_yaw_ = 0.0;
  double gimbal_omega_pitch_ = 0.0;

  auto_aim::ArmorName fallback_cand_name_ = auto_aim::ArmorName::not_armor;
  int fallback_name_streak_ = 0;
  int primary_hit_count_ = 0;

  /// @param parent 父跟踪 Module
  explicit ArmorTrackingProcess(ArmorTracker & parent) : Base(parent) {}

  void configure(const auto_aim::TrackParams & tp)
  {
    track_params = tp;
    solver = std::make_unique<auto_aim::Solver>(track_params);
    apply_track_params(track_params);
    reset_track_state();
    last_timestamp_ = std::chrono::steady_clock::now();
    ego_acc_.reset();
    last_R_gimbal2world_ = Eigen::Matrix3d::Identity();
    last_gimbal_t_ = {};
    has_last_gimbal_R_ = false;
    gimbal_omega_yaw_ = 0.0;
    gimbal_omega_pitch_ = 0.0;
    last_armor_name_.reset();
  }

  /// 写回丢失计数和 EKF/IMM 参数。正在跟踪的目标只更新前哨站定锚门限。
  void apply_track_params(const auto_aim::TrackParams & tp)
  {
    track_params = tp;
    min_detect_count_ = tp.min_detect_count;
    max_temp_lost_count_ = tp.max_temp_lost_count;
    outpost_max_temp_lost_count_ = tp.outpost_max_temp_lost_count;
    normal_temp_lost_count_ = max_temp_lost_count_;
    const auto robot = [](const auto_aim::RobotParams & cfg) -> RobotConfig {
      return {
        cfg.radius, cfg.armor_num,
        Eigen::Map<const Eigen::VectorXd>(cfg.p0.data(), cfg.p0.size())};
    };
    outpost_cfg_ = robot(tp.outpost);
    base_cfg_ = robot(tp.base);
    normal_cfg_ = robot(tp.normal);
    target_.set_outpost_anchor_params(
      track_params.ekf.outpost_anchor_enabled, track_params.ekf.outpost_anchor_min_count,
      track_params.ekf.outpost_anchor_sigma_gate);
  }

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(samples.chassis);
    this->InitBus(samples.reference);
    this->InitBus(fsm_state);
    this->initParam(params);
    track_params = assemble_track(params.value());
    generation = params.value().generation();
    configure(track_params);
    fsm_state.put(TrackerFsmState{state_, state_});
  }

  std::string state() const { return state_; }
  const auto_aim::EkfParams & ekf_params() const { return track_params.ekf; }

  int armor_num_for(auto_aim::ArmorName name) const
  {
    if (name == auto_aim::ArmorName::outpost) return outpost_cfg_.armor_num;
    if (name == auto_aim::ArmorName::base) return base_cfg_.armor_num;
    return normal_cfg_.armor_num;
  }

  const auto_aim::TrackState & current_target() const { return target_; }
  int fallback_name_streak() const { return fallback_name_streak_; }
  int primary_hit_count() const { return primary_hit_count_; }
  std::optional<Eigen::Vector2d> ego_acc() const { return ego_acc_; }

  static bool is_solved_valid(const auto_aim::Armor & a)
  {
    return a.ypd_in_world.allFinite() && a.xyz_in_world.allFinite() &&
           std::isfinite(a.ypr_in_world[0]) && a.ypd_in_world[2] > 0.05;
  }

  static std::optional<Eigen::Vector2d> world_acc(
    const io::ChassisState & cs, const Eigen::Matrix3d & rotation)
  {
    const Eigen::Vector3d world = rotation * Eigen::Vector3d(cs.acc_x, cs.acc_y, cs.acc_z);
    if (!world.allFinite()) return std::nullopt;
    return world.head<2>();
  }

  void clear_fallback_cand()
  {
    fallback_cand_name_ = auto_aim::ArmorName::not_armor;
    fallback_name_streak_ = 0;
  }

  void reset_track_state()
  {
    state_ = "lost";
    detect_count_ = 0;
    detect_miss_count_ = 0;
    temp_lost_count_ = 0;
    primary_hit_count_ = 0;
    clear_fallback_cand();
  }

  void update_gimbal_omega(std::chrono::steady_clock::time_point t)
  {
    const Eigen::Matrix3d R_curr = solver->R_gimbal2world();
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

  void advance_state_machine(bool found)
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
    } else if (state_ == "temp_lost") {
      if (found) {
        state_ = "tracking";
      } else {
        temp_lost_count_++;
        if (target_.name == auto_aim::ArmorName::outpost)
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

  bool acquire_target(
    std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t,
    bool presolved = false)
  {
    if (armors.empty()) return false;

    auto_aim::Armor * valid_armor = nullptr;
    for (auto & armor : armors) {
      if (!presolved) solver->solve(armor);
      if (is_solved_valid(armor)) {
        valid_armor = &armor;
        break;
      }
    }
    if (valid_armor == nullptr) return false;

    const RobotConfig * cfg;
    if (valid_armor->name == auto_aim::ArmorName::outpost)
      cfg = &outpost_cfg_;
    else if (valid_armor->name == auto_aim::ArmorName::base)
      cfg = &base_cfg_;
    else
      cfg = &normal_cfg_;

    target_ = auto_aim::TrackState(
      *valid_armor, t, cfg->radius, cfg->armor_num, cfg->p0, track_params.ekf);
    target_.set_outpost_anchor_params(
      track_params.ekf.outpost_anchor_enabled, track_params.ekf.outpost_anchor_min_count,
      track_params.ekf.outpost_anchor_sigma_gate);
    target_.set_gimbal_omega(gimbal_omega_yaw_, gimbal_omega_pitch_);
    primary_hit_count_ = 0;
    clear_fallback_cand();

    return true;
  }

  bool update_target(
    std::list<auto_aim::Armor> & armors, std::optional<io::ChassisState> cs,
    std::chrono::steady_clock::time_point t, bool presolved = false)
  {
    if (cs && track_params.ekf.enable_ego_acc) {
      ego_acc_ = world_acc(*cs, solver->R_gimbal2world());
    }
    target_.predict(t, ego_acc_);
    target_.set_gimbal_omega(gimbal_omega_yaw_, gimbal_omega_pitch_);

    if (armors.empty()) {
      clear_fallback_cand();
      return false;
    }

    std::vector<const auto_aim::Armor *> primary_batch;
    primary_batch.reserve(armors.size());
    for (auto & armor : armors) {
      if (armor.name != target_.name || armor.type != target_.armor_type) continue;
      if (!presolved) solver->solve(armor);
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
      (target_.name == auto_aim::ArmorName::outpost || target_.name == auto_aim::ArmorName::base);

    std::vector<const auto_aim::Armor *> fallback_batch;
    fallback_batch.reserve(armors.size());
    for (auto & armor : armors) {
      if (armor.name == target_.name && armor.type == target_.armor_type) continue;
      if (armor.type != target_.armor_type) continue;
      if (armor.name == auto_aim::ArmorName::not_armor) continue;
      const bool cand_is_static_struct =
        (armor.name == auto_aim::ArmorName::outpost || armor.name == auto_aim::ArmorName::base);
      if (cand_is_static_struct != target_is_static_struct) continue;

      if (!presolved) solver->solve(armor);
      if (is_solved_valid(armor)) fallback_batch.push_back(&armor);
    }

    std::vector<auto_aim::TrackState::MatchedArmor> matched;
    if (fallback_batch.empty() || !target_.update(fallback_batch, true, &matched)) {
      clear_fallback_cand();
      return false;
    }

    if (!target_is_static_struct) {
      bool uniform_normal = !matched.empty();
      auto_aim::ArmorName cand_name = auto_aim::ArmorName::not_armor;
      auto_aim::ArmorPriority cand_priority = target_.priority;
      for (const auto & m : matched) {
        const auto_aim::Armor * a = m.armor;
        if (a == nullptr || a->name == target_.name || a->confidence < 0.85) {
          uniform_normal = false;
          break;
        }
        if (cand_name == auto_aim::ArmorName::not_armor) {
          cand_name = a->name;
          cand_priority = a->priority;
        } else if (a->name != cand_name) {
          uniform_normal = false;
          break;
        }
      }

      if (uniform_normal && cand_name != auto_aim::ArmorName::not_armor) {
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
            auto_aim::ARMOR_NAMES[static_cast<int>(target_.name)],
            auto_aim::ARMOR_NAMES[static_cast<int>(fallback_cand_name_)], fallback_name_streak_);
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

  std::optional<auto_aim::TrackState> step_tracking(
    std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t,
    std::optional<io::ChassisState> cs = std::nullopt, bool presolved = false)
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
      found = acquire_target(armors, t, presolved);
    } else {
      found = update_target(armors, cs, t, presolved);
    }

    advance_state_machine(found);

    if (state_ != "lost" && target_.diverged()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("DEBUG", "[Tracker] TrackState diverged!");
#endif
      reset_track_state();
      return std::nullopt;
    }

    if (state_ != "lost" && target_.bad_converge()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("DEBUG", "[TrackState] Bad Converge Found!");
#endif
      reset_track_state();
      return std::nullopt;
    }

    if (state_ == "lost") return std::nullopt;

    last_armor_name_ = target_.name;
    return target_;
  }

  /// 用图像时刻的云台姿态解算并跟踪。没有姿态时只回传本帧装甲板。
  ///
  /// @param frame 选板后的装甲板帧
  /// @return 最新目标可为空；规划空目标时不下发
  TrackFrame apply(const ArmorFrame & frame)
  {
    if (params.value().advanced(generation)) {
      track_params = assemble_track(params.value());
      solver->apply_params(track_params);
      apply_track_params(track_params);
    }
    TrackFrame out;
    out.armors = frame.armors;
    const auto pose = samples.at(frame.image.timestamp);
    if (!pose) {
      return out;
    }
    solver->set_R_gimbal2world(pose->q);
    std::optional<io::ChassisState> cs;
    if (auto sample = samples.chassis.at(to_ts(frame.image.timestamp))) {
      cs = *sample->get();
    }
    const auto * latest_rs = samples.reference.latest();
    if (latest_rs != nullptr && latest_rs->right_down) {
      auto_aim::Target::lock(out.armors, last_armor_name_);
    }
    out.target = step_tracking(out.armors, frame.image.timestamp, cs, false);
    const auto prev = fsm_state.get_or(TrackerFsmState{}).state;
    fsm_state.put(TrackerFsmState{state_, prev});
    return out;
  }
};

}  // namespace modules
