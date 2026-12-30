#pragma once

#include <fmt/core.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <Eigen/Dense>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "modules/tracker_telemetry.hpp"
#endif
#include <opencv2/opencv.hpp>

#include "Driver/command.hpp"
#include "Driver/navigation.hpp"
#include "Driver/serial_bus/protocol.hpp"
#include "Driver/usbcamera/usbcamera.hpp"
#include "methods/armor.hpp"
#include "methods/detector/yolo.hpp"
#include "methods/omniperception/decider.hpp"
#include "methods/omniperception/detection.hpp"
#include "methods/omniperception/perceptron.hpp"
#include "methods/params/track_params.hpp"
#include "methods/planner/aimer.hpp"
#include "methods/shooter/shooter.hpp"
#include "methods/target/target.hpp"
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include "methods/tracker/kalman_markers.hpp"
#endif
#include "methods/tracker/solver/solver.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/detector/frame.hpp"
#include "modules/params/assemble.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace modules::perception
{
using namespace std::chrono_literals;

/// 运行时资源在启动阶段创建，导出结构时无需连接外设。
template <typename Parent>
struct SentryProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  SerialSamples samples;
  tact::ParamReader params;
  auto_aim::TrackParams track;
  AimParams aim;
  SentryParams sentry;
  auto_aim::DetectParams detect;
  io::USBCamera * usbcam1 = nullptr;
  io::USBCamera * usbcam2 = nullptr;
  io::USBCamera * usbcam3 = nullptr;
  io::USBCamera * usbcam4 = nullptr;
  io::Navigation * ros2 = nullptr;
  std::uint64_t generation = ~std::uint64_t{0};
  void init() override
  {
    this->InitBus(samples.gimbal);
    this->initParam(params);
#ifndef TACT_DUMP_NS
    const auto & snapshot = params.value();
    track = assemble_track(snapshot);
    aim = assemble_aim(snapshot);
    sentry = assemble_sentry(snapshot);
    detect = assemble_detect(snapshot);
    generation = snapshot.generation();
    state = std::make_unique<State>(*this);
#endif
  }

  struct State
  {
    struct RobotConfig
    {
      double radius = 0.2;
      int armor_num = 4;
      Eigen::VectorXd p0;
    };

    io::Navigation * ros2;
    SentryProcess & owner;
    auto_aim::Solver solver;
    auto_aim::Aimer aimer;
    auto_aim::Shooter shooter;
    omniperception::Decider decider;
    omniperception::Perceptron perceptron;

    int min_detect_count_ = 0;
    int max_temp_lost_count_ = 0;
    int normal_temp_lost_count_ = 0;
    int outpost_max_temp_lost_count_ = 0;
    int detect_count_ = 0;
    int detect_miss_count_ = 0;
    int temp_lost_count_ = 0;
    std::string state_ = "lost";
    std::string pre_state_ = "lost";
    auto_aim::TrackState target_;
    std::chrono::steady_clock::time_point last_timestamp_{std::chrono::steady_clock::now()};
    auto_aim::ArmorPriority omni_target_priority_ = auto_aim::ArmorPriority::fifth;
    std::optional<Eigen::Vector2d> ego_acc_;
    std::optional<auto_aim::ArmorName> last_armor_name_;

    auto_aim::EkfParams ekf_params_{};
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

    explicit State(SentryProcess & process)
    : ros2(process.ros2),
      owner(process),
      solver(process.track),
      aimer(process.aim),
      shooter(process.aim),
      decider(process.sentry, process.detect),
      perceptron(
        process.usbcam1, process.usbcam2, process.usbcam3, process.usbcam4, process.sentry,
        process.detect)
    {
      apply_track_params(process.track);
    }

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

    void apply_track_params(const auto_aim::TrackParams & tp)
    {
      min_detect_count_ = tp.min_detect_count;
      max_temp_lost_count_ = tp.max_temp_lost_count;
      outpost_max_temp_lost_count_ = tp.outpost_max_temp_lost_count;
      normal_temp_lost_count_ = max_temp_lost_count_;
      ekf_params_ = tp.ekf;
      const auto robot = [](const auto_aim::RobotParams & cfg) -> RobotConfig {
        return {
          cfg.radius, cfg.armor_num,
          Eigen::Map<const Eigen::VectorXd>(cfg.p0.data(), cfg.p0.size())};
      };
      outpost_cfg_ = robot(tp.outpost);
      base_cfg_ = robot(tp.base);
      normal_cfg_ = robot(tp.normal);
      target_.set_outpost_anchor_params(
        ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
        ekf_params_.outpost_anchor_sigma_gate);
    }

    void clear_fallback_cand()
    {
      fallback_cand_name_ = auto_aim::ArmorName::not_armor;
      fallback_name_streak_ = 0;
    }

    void reset_track_state()
    {
      state_ = "lost";
      pre_state_ = "lost";
      detect_count_ = 0;
      detect_miss_count_ = 0;
      temp_lost_count_ = 0;
      primary_hit_count_ = 0;
      clear_fallback_cand();
    }

    void update_gimbal_omega(std::chrono::steady_clock::time_point t)
    {
      const Eigen::Matrix3d R_curr = solver.R_gimbal2world();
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
      std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t)
    {
      if (armors.empty()) return false;

      auto_aim::Armor * valid_armor = nullptr;
      for (auto & armor : armors) {
        solver.solve(armor);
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
        *valid_armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_);
      target_.set_outpost_anchor_params(
        ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
        ekf_params_.outpost_anchor_sigma_gate);
      target_.set_gimbal_omega(gimbal_omega_yaw_, gimbal_omega_pitch_);
      primary_hit_count_ = 0;
      clear_fallback_cand();

      return true;
    }

    bool update_target(
      std::list<auto_aim::Armor> & armors, std::optional<io::ChassisState> cs,
      std::chrono::steady_clock::time_point t)
    {
      if (cs && ekf_params_.enable_ego_acc) {
        ego_acc_ = world_acc(*cs, solver.R_gimbal2world());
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
        solver.solve(armor);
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

        solver.solve(armor);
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

    std::tuple<omniperception::DetectionResult, std::list<auto_aim::TrackState>>
    track_with_omniperception(
      const std::vector<omniperception::DetectionResult> & detection_queue,
      std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t,
      std::optional<io::ChassisState> cs = std::nullopt)
    {
      omniperception::DetectionResult switch_target{std::list<auto_aim::Armor>(), t, 0, 0};
      omniperception::DetectionResult temp_target{std::list<auto_aim::Armor>(), t, 0, 0};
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
        found = acquire_target(armors, t);
      } else if (
        state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
        found = acquire_target(armors, t);
#ifdef AUTO_AIM_WITH_OMNISCOPE
        omniscope::log(
          "DEBUG", "auto_aim switch target to {}", auto_aim::ARMOR_NAMES[armors.front().name]);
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
        found = acquire_target(armors, t);
      } else {
        found = update_target(armors, cs, t);
      }

      pre_state_ = state_;
      advance_state_machine(found);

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

    void apply(const modules::ArmorFrame & frame)
    {
      if (owner.params.value().advanced(owner.generation)) {
        const auto & snapshot = owner.params.value();
        owner.track = assemble_track(snapshot);
        owner.aim = assemble_aim(snapshot);
        owner.sentry = assemble_sentry(snapshot);
        owner.detect = assemble_detect(snapshot);
        solver.apply_params(owner.track);
        apply_track_params(owner.track);
        aimer.apply_params(owner.aim);
        shooter.apply_params(owner.aim);
        decider.apply_params(owner.sentry);
      }
      const auto timestamp = frame.image.timestamp;
      const auto gs = owner.samples.at(timestamp - 1ms);
      if (!gs) return;
      const auto q = gs->q;
      /// 自瞄核心逻辑
      solver.set_R_gimbal2world(q);

      Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

      auto armors = frame.armors;

      decider.get_invincible_armor(ros2->subscribe_enemy_status());

      decider.armor_filter(armors);

      decider.set_priority(armors);

      auto detection_queue = perceptron.get_detection_queue();

      decider.sort(detection_queue);

      auto_aim::Target::rank(armors);
      auto [switch_target, targets] = track_with_omniperception(detection_queue, armors, timestamp);

#ifdef AUTO_AIM_WITH_OMNISCOPE
      nlohmann::json plot_data;
      nlohmann::json cache_data;
      plot_data["detect_fps"] = frame.detect_fps;
      plot_data["armor_num"] = static_cast<int>(armors.size());
      if (!targets.empty()) {
        append_ekf_plot(plot_data, targets.front());
        append_ekf_cache(cache_data, targets.front());
        omniscope::plot_markers(tools::viz::kalman_markers(targets.front()));
      } else {
        plot_data["target_yaw_vel"] = 0.0;
      }
      omniscope::plot(plot_data);
      if (!cache_data.empty()) {
        omniscope::cache(cache_data);
      }
#endif

      io::Command command{false, false, 0, 0};

      /// 全向感知逻辑
      if (state_ == "switching") {
        command.control = switch_target.armors.empty() ? false : true;
        command.shoot = false;
        command.pitch = tools::limit_rad(switch_target.delta_pitch);
        command.yaw = tools::limit_rad(switch_target.delta_yaw + gimbal_pos[0]);
      }

      else if (state_ == "lost") {
        command = decider.decide(detection_queue);
        command.yaw = tools::limit_rad(command.yaw + gimbal_pos[0]);
      }

      else {
        command = aimer.aim(targets, timestamp, gs->bullet_speed);
      }

      /// 发射逻辑
      command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos);
      // command.shoot = false;

      owner.parent().send_command(command);

      /// ROS2通信
      Eigen::Vector4d target_info = decider.get_target_info(armors, targets);

      ros2->publish(target_info);
    }
  };

  std::unique_ptr<State> state;

  void apply(const modules::ArmorFrame & frame) { state->apply(frame); }
};
}  // namespace modules::perception
