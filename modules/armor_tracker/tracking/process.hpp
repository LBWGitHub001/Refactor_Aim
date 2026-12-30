#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

#include "methods/target/target.hpp"
#include "methods/tracker/gimbal_omega.hpp"
#include "methods/tracker/target_updater.hpp"
#include "modules/armor_tracker/fsm_state.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/tracker_telemetry.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

struct ArmorTracker;

/// 跟踪适配过程：FSM 状态及计数统一寄存于 LSM（`"TrackerState"`），纯数值建轨/更新由 `TargetUpdater` 执行。
struct ArmorTrackingProcess : tact::Process<ArmorTracker>
{
  using Base = tact::Process<ArmorTracker>;

  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::TargetUpdater> updater;
  auto_aim::GimbalOmegaEstimator omega;
  auto_aim::TrackState target;

  std::chrono::steady_clock::time_point last_timestamp_{std::chrono::steady_clock::now()};
  std::optional<auto_aim::ArmorName> last_armor_name_;

  SerialSamples samples;
  tact::LocalRW<TrackerFsmState, "TrackerState"> fsm_state;
  tact::ParamReader params;
  auto_aim::TrackParams track_params;
  std::uint64_t generation = ~std::uint64_t{0};
  bool kalman_marker_active_ = false;

  /// @param parent 父跟踪 Module
  explicit ArmorTrackingProcess(ArmorTracker & parent);

  void init() override;

  TrackerFsm state() const
  {
    return fsm_state.bound() ? fsm_state.get_or(TrackerFsmState{}).state : TrackerFsm::Lost;
  }

  void reset_fsm()
  {
    if (fsm_state.bound()) {
      auto fsm = fsm_state.get_or(TrackerFsmState{});
      fsm.pre_state = fsm.state;
      fsm.reset();
      fsm_state.put(fsm);
    }
    if (updater) updater->reset();
  }

  /// 用图像时刻的云台姿态做世界系变换、按需 BA 与 IMM 跟踪。没有姿态时只回传本帧装甲板。
  TrackFrame apply(const ArmorFrame & frame, const std::optional<io::GimbalState> & pose)
  {
    if (params.value().advanced(generation)) {
      track_params = assemble_track(params.value());
      solver->apply_params(track_params);
      updater->apply_params(track_params);
      target.set_outpost_anchor_params(
        track_params.ekf.outpost_anchor_enabled, track_params.ekf.outpost_anchor_min_count,
        track_params.ekf.outpost_anchor_sigma_gate);
    }
    TrackFrame out;
    out.armors = frame.armors;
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

    auto fsm = fsm_state.get_or(TrackerFsmState{});
    const TrackerFsm prev_state = fsm.state;

    const double dt = tools::delta_time(frame.image.timestamp, last_timestamp_);
    last_timestamp_ = frame.image.timestamp;
    omega.update(solver->R_gimbal2world(), frame.image.timestamp);

    if (fsm.state != TrackerFsm::Lost && dt > 0.1) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
#endif
      fsm.reset();
      updater->reset();
    }

    const bool found =
      (fsm.state == TrackerFsm::Lost)
        ? updater->acquire(
            out.armors, frame.image.timestamp, omega.omega_yaw(), omega.omega_pitch(), target,
            false)
        : updater->update(
            out.armors, cs, frame.image.timestamp, omega.omega_yaw(), omega.omega_pitch(), target,
            false);

    const int max_lost = (target.name == auto_aim::ArmorName::outpost)
                           ? track_params.outpost_max_temp_lost_count
                           : track_params.max_temp_lost_count;
    if (fsm.advance(found, track_params.min_detect_count, max_lost)) {
      updater->clear_fallback();
    }

    if (fsm.state != TrackerFsm::Lost && (target.diverged() || target.bad_converge())) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log(
        "DEBUG", target.diverged() ? "[Tracker] TrackState diverged!" : "[TrackState] Bad Converge Found!");
#endif
      fsm.reset();
      updater->reset();
    }

    fsm.pre_state = prev_state;
    fsm_state.put(fsm);

    if (fsm.state != TrackerFsm::Lost) {
      last_armor_name_ = target.name;
      out.target = target;
    }

#ifdef AUTO_AIM_WITH_OMNISCOPE
    nlohmann::json plot_data;
    nlohmann::json cache_data;
    plot_data["camera_fps"] = frame.image.fps;
    plot_data["detect_fps"] = frame.detect_fps;
    plot_data["tracker_state"] = static_cast<int>(fsm.state);
    plot_data["armor_num"] = static_cast<int>(out.armors.size());

    // 1. Kalman 观测量（核心角度/距离实时画曲线，直角坐标与原始角入 cache）
    if (!out.armors.empty()) {
      const auto_aim::Armor * obs_armor = &out.armors.front();
      if (out.target.has_value()) {
        for (const auto & a : out.armors) {
          if (a.name == out.target->name && a.type == out.target->armor_type) {
            obs_armor = &a;
            break;
          }
        }
      }
      plot_data["obs_yaw"] = obs_armor->ypd_in_world[0];
      plot_data["obs_pitch"] = obs_armor->ypd_in_world[1];
      plot_data["obs_dist"] = obs_armor->ypd_in_world[2];
      plot_data["obs_armor_yaw"] = obs_armor->ypr_in_world[0];
      cache_data["obs_x"] = obs_armor->xyz_in_world[0];
      cache_data["obs_y"] = obs_armor->xyz_in_world[1];
      cache_data["obs_z"] = obs_armor->xyz_in_world[2];
      cache_data["measure_yaw"] = obs_armor->yaw_raw;
    }

    const auto ego_acc = updater ? updater->ego_acc() : std::nullopt;
    cache_data["ego_acc_valid"] = ego_acc.has_value() ? 1 : 0;
    cache_data["ego_acc_world_x"] = ego_acc.has_value() ? ego_acc->x() : 0.0;
    cache_data["ego_acc_world_y"] = ego_acc.has_value() ? ego_acc->y() : 0.0;
    if (cs.has_value()) {
      cache_data["acc_x"] = cs->acc_x;
      cache_data["acc_y"] = cs->acc_y;
      cache_data["acc_z"] = cs->acc_z;
    }

    // 2. Kalman 状态量（plot 精简曲线；协方差/加速度/IMM 诊断/卡方入 cache）
    if (out.target.has_value()) {
      const auto & t = *out.target;
      append_ekf_plot(plot_data, t);
      append_ekf_cache(cache_data, t);

      omniscope::plot_markers(tools::viz::kalman_markers(t));
      kalman_marker_active_ = true;
    } else {
      plot_data["target_yaw_vel"] = 0.0;
      if (kalman_marker_active_) {
        omniscope::plot_markers(tools::viz::kalman_markers_clear());
        kalman_marker_active_ = false;
      }
    }
    omniscope::plot(plot_data);
    if (!cache_data.empty()) {
      omniscope::cache(cache_data);
    }
#endif
    return out;
  }

};

}  // namespace modules
