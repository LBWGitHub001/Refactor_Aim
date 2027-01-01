#ifndef MODULES_PLANNER_TELEMETRY_PROCESS_HPP
#define MODULES_PLANNER_TELEMETRY_PROCESS_HPP

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "modules/planner/fsm_state.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

namespace modules
{

/// 规划遥测与可视化过程：只读 LSM `"PlannerState"`，负责 OmniScope plot/cache/3D 弹道与 `PlanViz`。
template <typename Parent>
struct PlannerTelemetryProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

  tact::LocalRead<PlannerFsmState, "PlannerState"> fsm_state;
  std::chrono::steady_clock::time_point t0{};
  bool published_active_viz = false;
  std::uint16_t last_bullet_count = 0;
  bool has_last_bullet_count = false;
  bool ballistics_marker_active = false;
  std::chrono::steady_clock::time_point last_idle_plot_time{};
  bool has_idle_plot_time = false;

  explicit PlannerTelemetryProcess(Parent & parent) : Base(parent) {}

  void init() override
  {
    this->InitBus(fsm_state);
    t0 = std::chrono::steady_clock::now();
    published_active_viz = false;
    last_bullet_count = 0;
    has_last_bullet_count = false;
    ballistics_marker_active = false;
    last_idle_plot_time = {};
    has_idle_plot_time = false;
  }

  std::optional<PlanVizFrame> clear_viz_if_active(std::chrono::steady_clock::time_point now)
  {
    if (!published_active_viz) return std::nullopt;
    PlanVizFrame clear;
    clear.timestamp = now;
    clear.has_sample = false;
    clear.control = false;
    published_active_viz = false;
    return clear;
  }

  void publish_idle(
    const io::GimbalState & gs, double mpc_period_s, std::chrono::steady_clock::time_point now)
  {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    if (ballistics_marker_active) {
      omniscope::plot_markers(tools::viz::ballistics_markers_clear());
      ballistics_marker_active = false;
    }
    const double dt_idle =
      has_idle_plot_time ? tools::delta_time(now, last_idle_plot_time) : mpc_period_s;
    if (dt_idle < mpc_period_s) return;

    last_idle_plot_time = now;
    has_idle_plot_time = true;
    const bool fired = has_last_bullet_count && (gs.bullet_count > last_bullet_count);
    last_bullet_count = gs.bullet_count;
    has_last_bullet_count = true;

    nlohmann::json plot_data;
    plot_data["gimbal_yaw"] = gs.yaw;
    plot_data["gimbal_pitch"] = gs.pitch;
    plot_data["fire"] = 0;
    omniscope::plot(plot_data);

    nlohmann::json cache_data;
    cache_data["t"] = tools::delta_time(now, t0);
    cache_data["gimbal_yaw"] = gs.yaw;
    cache_data["gimbal_pitch"] = gs.pitch;
    cache_data["gimbal_yaw_vel"] = gs.yaw_vel;
    cache_data["gimbal_pitch_vel"] = gs.pitch_vel;
    cache_data["gimbal_qw"] = gs.q.w();
    cache_data["gimbal_qx"] = gs.q.x();
    cache_data["gimbal_qy"] = gs.q.y();
    cache_data["gimbal_qz"] = gs.q.z();
    cache_data["bullet_speed"] = gs.bullet_speed;
    cache_data["bullet_count"] = gs.bullet_count;
    cache_data["gimbal_mode"] = static_cast<int>(gs.mode);
    cache_data["fired"] = fired ? 1 : 0;
    omniscope::cache(cache_data);
#else
    (void)gs;
    (void)mpc_period_s;
    (void)now;
#endif
  }

  void publish_tracking(
    const SolveOutput & solved, const io::GimbalState & gs, bool fire,
    std::chrono::steady_clock::time_point now)
  {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    const auto & plan = solved.plan;
    const double yaw_err =
      tools::limit_rad(static_cast<double>(plan.target_yaw) - static_cast<double>(gs.yaw));
    const double pitch_err =
      static_cast<double>(plan.target_pitch) - static_cast<double>(gs.pitch);
    const bool fired = has_last_bullet_count && (gs.bullet_count > last_bullet_count);
    last_bullet_count = gs.bullet_count;
    has_last_bullet_count = true;

    nlohmann::json plot_data;
    plot_data["gimbal_yaw"] = gs.yaw;
    plot_data["gimbal_pitch"] = gs.pitch;
    plot_data["plan_yaw"] = plan.yaw;
    plot_data["plan_pitch"] = plan.pitch;
    plot_data["plan_yaw_vel"] = plan.yaw_vel;
    plot_data["plan_pitch_vel"] = plan.pitch_vel;
    plot_data["plan_yaw_acc"] = plan.yaw_acc;
    plot_data["plan_pitch_acc"] = plan.pitch_acc;
    plot_data["plan_yaw0"] = plan.yaw0;
    plot_data["plan_pitch0"] = plan.pitch0;
    plot_data["plan_dist"] = plan.dist;
    plot_data["fire"] = fire ? 1 : 0;
    plot_data["yp_error"] = std::hypot(yaw_err, pitch_err);
    plot_data["fire_thresh"] = solved.fire_thresh;
    omniscope::plot(plot_data);

    nlohmann::json cache_data;
    cache_data["t"] = tools::delta_time(now, t0);
    cache_data["gimbal_yaw"] = gs.yaw;
    cache_data["gimbal_pitch"] = gs.pitch;
    cache_data["gimbal_yaw_vel"] = gs.yaw_vel;
    cache_data["gimbal_pitch_vel"] = gs.pitch_vel;
    cache_data["gimbal_qw"] = gs.q.w();
    cache_data["gimbal_qx"] = gs.q.x();
    cache_data["gimbal_qy"] = gs.q.y();
    cache_data["gimbal_qz"] = gs.q.z();
    cache_data["bullet_speed"] = gs.bullet_speed;
    cache_data["bullet_count"] = gs.bullet_count;
    cache_data["gimbal_mode"] = static_cast<int>(gs.mode);
    cache_data["plan_target_yaw"] = plan.target_yaw;
    cache_data["plan_target_pitch"] = plan.target_pitch;
    cache_data["plan_target_age"] = plan.target_age;
    cache_data["plan_delay_time"] = plan.delay_time;
    cache_data["plan_fly_time"] = plan.fly_time;
    cache_data["plan_hit_dt"] = plan.hit_dt;
    cache_data["fired"] = fired ? 1 : 0;
    cache_data["k_skip"] = plan.k_skip;
    cache_data["is_lock"] = plan.is_lock ? 1 : 0;
    cache_data["fire_mpc"] = plan.fire_mpc ? 1 : 0;
    cache_data["yp_error_yaw"] = yaw_err;
    cache_data["yp_error_pitch"] = pitch_err;
    omniscope::cache(cache_data);

    // 三维弹道曲线与预测命中点 Marker（plan.pitch 抬头为正）
    if (plan.control && plan.dist > 0.1) {
      omniscope::plot_markers(tools::viz::ballistics_markers(
        plan.yaw, plan.pitch, gs.bullet_speed, plan.dist, &solved.debug_xyza));
      ballistics_marker_active = true;
    } else if (ballistics_marker_active) {
      omniscope::plot_markers(tools::viz::ballistics_markers_clear());
      ballistics_marker_active = false;
    }
#else
    (void)solved;
    (void)gs;
    (void)fire;
    (void)now;
#endif
  }

  std::optional<PlanVizFrame> apply(
    const SolveOutput & solved, const std::optional<io::GimbalState> & gimbal, bool fire,
    double mpc_period_s, std::chrono::steady_clock::time_point now)
  {
    const auto fsm = fsm_state.get_or(PlannerFsmState{});
    switch (fsm.state) {
      case PlanState::NoGimbal:
        return clear_viz_if_active(now);

      case PlanState::Idle:
        if (gimbal.has_value()) {
          publish_idle(*gimbal, mpc_period_s, now);
        }
        return clear_viz_if_active(now);

      case PlanState::Tracking: {
        if (!solved.has_plan || !solved.is_full_solve || !gimbal.has_value()) {
          return std::nullopt;
        }
        publish_tracking(solved, *gimbal, fire, now);
        PlanVizFrame viz;
        viz.timestamp = now;
        viz.has_sample = true;
        viz.control = solved.plan.control;
        viz.aim_debug.xyza = solved.debug_xyza;
        viz.aim_debug.valid = solved.plan.control;
        published_active_viz = solved.plan.control;
        return viz;
      }
    }
    return std::nullopt;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_TELEMETRY_PROCESS_HPP
