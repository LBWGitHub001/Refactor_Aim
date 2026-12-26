#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

#include "methods/target/target.hpp"
#include "methods/tracker/gimbal_omega.hpp"
#include "methods/tracker/target_updater.hpp"
#include "modules/armor_tracker/fsm_state.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

struct ArmorTracker;

/// 跟踪适配与 FSM 调度过程：FSM 状态由本过程维护，纯数值建轨/更新由 `TargetUpdater` 执行。
struct ArmorTrackingProcess : tact::Process<ArmorTracker>
{
  using Base = tact::Process<ArmorTracker>;

  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::TargetUpdater> updater;
  auto_aim::GimbalOmegaEstimator omega;
  auto_aim::TrackState target;

  TrackerFsm state_ = TrackerFsm::Lost;
  int detect_count_ = 0;
  int detect_miss_count_ = 0;
  int temp_lost_count_ = 0;
  std::chrono::steady_clock::time_point last_timestamp_{std::chrono::steady_clock::now()};
  std::optional<auto_aim::ArmorName> last_armor_name_;

  SerialSamples samples;
  tact::LocalRW<TrackerFsmState, "TrackerState"> fsm_state;
  tact::ParamReader params;
  auto_aim::TrackParams track_params;
  std::uint64_t generation = ~std::uint64_t{0};

  /// @param parent 父跟踪 Module
  explicit ArmorTrackingProcess(ArmorTracker & parent) : Base(parent) {}

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(samples.chassis);
    this->InitBus(samples.reference);
    this->InitBus(fsm_state);
    this->initParam(params);
    track_params = assemble_track(params.value());
    generation = params.value().generation();
    solver = std::make_unique<auto_aim::Solver>(track_params);
    updater = std::make_unique<auto_aim::TargetUpdater>(track_params, *solver);
    target.set_outpost_anchor_params(
      track_params.ekf.outpost_anchor_enabled, track_params.ekf.outpost_anchor_min_count,
      track_params.ekf.outpost_anchor_sigma_gate);
    reset_fsm();
    fsm_state.put(TrackerFsmState{state_, state_});
  }

  TrackerFsm state() const { return state_; }

  void reset_fsm()
  {
    state_ = TrackerFsm::Lost;
    detect_count_ = 0;
    detect_miss_count_ = 0;
    temp_lost_count_ = 0;
    if (updater) updater->reset();
  }

  void advance_fsm(bool found)
  {
    switch (state_) {
      case TrackerFsm::Lost:
        if (!found) return;
        state_ = TrackerFsm::Detecting;
        detect_count_ = 1;
        detect_miss_count_ = 0;
        return;
      case TrackerFsm::Detecting:
        if (found) {
          detect_count_++;
          detect_miss_count_ = 0;
          if (detect_count_ >= track_params.min_detect_count) {
            state_ = TrackerFsm::Tracking;
          }
          return;
        }
        detect_miss_count_++;
        if (detect_miss_count_ > 1) {
          detect_count_ = 0;
          detect_miss_count_ = 0;
          if (updater) updater->clear_fallback();
          state_ = TrackerFsm::Lost;
        }
        return;
      case TrackerFsm::Tracking:
        if (found) return;
        temp_lost_count_ = 1;
        state_ = TrackerFsm::TempLost;
        return;
      case TrackerFsm::TempLost:
        if (found) {
          state_ = TrackerFsm::Tracking;
          return;
        }
        temp_lost_count_++;
        {
          const int max_lost = (target.name == auto_aim::ArmorName::outpost)
                                 ? track_params.outpost_max_temp_lost_count
                                 : track_params.max_temp_lost_count;
          if (temp_lost_count_ > max_lost) {
            if (updater) updater->clear_fallback();
            state_ = TrackerFsm::Lost;
          }
        }
        return;
    }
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

    const double dt = tools::delta_time(frame.image.timestamp, last_timestamp_);
    last_timestamp_ = frame.image.timestamp;
    omega.update(solver->R_gimbal2world(), frame.image.timestamp);

    if (state_ != TrackerFsm::Lost && dt > 0.1) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
#endif
      reset_fsm();
    }

    const bool found =
      (state_ == TrackerFsm::Lost)
        ? updater->acquire(
            out.armors, frame.image.timestamp, omega.omega_yaw(), omega.omega_pitch(), target,
            false)
        : updater->update(
            out.armors, cs, frame.image.timestamp, omega.omega_yaw(), omega.omega_pitch(), target,
            false);

    advance_fsm(found);

    if (state_ != TrackerFsm::Lost && (target.diverged() || target.bad_converge())) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log(
        "DEBUG", target.diverged() ? "[Tracker] TrackState diverged!" : "[TrackState] Bad Converge Found!");
#endif
      reset_fsm();
    }

    const auto prev = fsm_state.get_or(TrackerFsmState{}).state;
    fsm_state.put(TrackerFsmState{state_, prev});

    if (state_ != TrackerFsm::Lost) {
      last_armor_name_ = target.name;
      out.target = target;
    }
    return out;
  }

  /// 兼容单参重载：自行查询云台姿态。
  TrackFrame apply(const ArmorFrame & frame)
  {
    return apply(frame, samples.at(frame.image.timestamp));
  }
};

}  // namespace modules
