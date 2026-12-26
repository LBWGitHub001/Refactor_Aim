#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>

#include "methods/tracker/solver/solver.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/uart/topics.hpp"
#include "tools/img_tools.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

namespace modules
{

struct DebugVizModule;

/// 调试渲染与遥测过程：挂在 DebugVizModule 上，遵循 4 条画图正确性约束。
struct RenderProcess : tact::Process<DebugVizModule>
{
  using Base = tact::Process<DebugVizModule>;

  tact::ParamReader params_;
  tact::GlobalRead<ImageFrame, "ImageFrame"> image_bus_;
  tact::GlobalRead<TrackVizFrame, "TrackViz"> track_viz_bus_;
  tact::GlobalRead<PlanVizFrame, "PlanViz"> plan_viz_bus_;

  std::unique_ptr<auto_aim::Solver> solver_;
  auto_aim::TrackParams track_params_;
  std::uint64_t generation_ = ~std::uint64_t{0};
  std::uint64_t last_processed_frame_id_ = 0;
  std::uint64_t last_drawn_frame_id_ = 0;
  std::uint64_t viz_drop_count_ = 0;
  std::uint64_t drawn_count_ = 0;
  std::uint64_t telemetry_count_ = 0;
  std::uint16_t last_bullet_count_ = 0;
  bool has_last_bullet_count_ = false;

  explicit RenderProcess(DebugVizModule & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params_);
    this->InitBus(image_bus_, track_viz_bus_, plan_viz_bus_);
    track_params_ = assemble_track(params_.value());
    generation_ = params_.value().generation();
    solver_ = std::make_unique<auto_aim::Solver>(track_params_);
  }

  void apply()
  {
    if (params_.value().advanced(generation_)) {
      track_params_ = assemble_track(params_.value());
      if (solver_) {
        solver_->apply_params(track_params_);
      }
    }

    // 1. 以 TrackViz 为唯一时间锚点（零拷贝共享所有权句柄）。
    const auto track_handle = track_viz_bus_.latest_handle();
    if (!track_handle || !(*track_handle)) {
      return;
    }
    const TrackVizFrame & track_viz = **track_handle;

    // 2. 读取最新 PlanVizFrame（零拷贝共享所有权句柄）。
    const auto plan_handle = plan_viz_bus_.latest_handle();
    const bool has_plan = plan_handle.has_value() && static_cast<bool>(*plan_handle);
    const PlanVizFrame empty_plan{};
    const PlanVizFrame & plan_viz = has_plan ? **plan_handle : empty_plan;

#ifdef AUTO_AIM_WITH_OMNISCOPE
    // 3. 标量遥测单次上报。
    nlohmann::json data;
    data["camera_fps"] = track_viz.ref.camera_fps;
    data["viz_drop_count"] = viz_drop_count_;
    if (has_plan && plan_viz.has_sample) {
      data["t"] = plan_viz.t;
      data["gimbal_yaw"] = plan_viz.gimbal_yaw;
      data["gimbal_yaw_vel"] = plan_viz.gimbal_yaw_vel;
      data["gimbal_pitch"] = plan_viz.gimbal_pitch;
      data["gimbal_pitch_vel"] = plan_viz.gimbal_pitch_vel;
      data["plan_yaw"] = plan_viz.plan_yaw;
      data["plan_yaw_vel"] = plan_viz.plan_yaw_vel;
      data["plan_yaw_acc"] = plan_viz.plan_yaw_acc;
      data["plan_pitch"] = plan_viz.plan_pitch;
      data["plan_pitch_vel"] = plan_viz.plan_pitch_vel;
      data["plan_pitch_acc"] = plan_viz.plan_pitch_acc;
      data["plan_pitch0"] = plan_viz.plan_pitch0;
      data["plan_yaw0"] = plan_viz.plan_yaw0;
      data["plan_target_yaw"] = plan_viz.plan_target_yaw;
      data["k_skip"] = plan_viz.k_skip;
      data["is_lock"] = plan_viz.is_lock ? 1 : 0;
      data["fire_mpc"] = plan_viz.fire_mpc ? 1 : 0;
      data["yp_error_yaw"] = plan_viz.yp_error[0];
      data["yp_error_pitch"] = plan_viz.yp_error[1];
      data["yp_error"] = std::hypot(plan_viz.yp_error[0], plan_viz.yp_error[1]);
      data["fire_thresh"] = plan_viz.fire_thresh;
      data["plan_dist"] = plan_viz.plan_dist;
      data["plan_target_age"] = plan_viz.plan_target_age;
      data["plan_delay_time"] = plan_viz.plan_delay_time;
      data["plan_fly_time"] = plan_viz.plan_fly_time;
      data["plan_hit_dt"] = plan_viz.plan_hit_dt;
      data["fire"] = plan_viz.fire ? 1 : 0;
      const bool fired =
        has_last_bullet_count_ && (plan_viz.bullet_count > last_bullet_count_);
      last_bullet_count_ = plan_viz.bullet_count;
      has_last_bullet_count_ = true;
      data["fired"] = fired ? 1 : 0;
      if (plan_viz.has_ekf) {
        data["target_x"] = plan_viz.ekf_state[0];
        data["target_vx"] = plan_viz.ekf_state[1];
        data["target_y"] = plan_viz.ekf_state[2];
        data["target_vy"] = plan_viz.ekf_state[3];
        data["target_z"] = plan_viz.ekf_state[4];
        data["target_vz"] = plan_viz.ekf_state[5];
        data["target_yaw"] = plan_viz.ekf_state[6];
        data["target_yaw_vel"] = plan_viz.ekf_state[7];
        data["w"] = plan_viz.ekf_state[7];
      } else {
        data["w"] = 0.0;
      }
      if (plan_viz.has_imm) {
        data["mu_cv"] = plan_viz.mu_cv;
        data["mu_ca"] = plan_viz.mu_ca;
      }
      if (plan_viz.has_chassis) {
        data["acc_x"] = plan_viz.acc_x;
        data["acc_y"] = plan_viz.acc_y;
        data["acc_z"] = plan_viz.acc_z;
      } else if (plan_viz.has_obs) {
        data["obs_yaw"] = plan_viz.obs_yaw;
        data["obs_pitch"] = plan_viz.obs_pitch;
        data["obs_dist"] = plan_viz.obs_dist;
        data["obs_armor_yaw"] = plan_viz.obs_armor_yaw;
      }
    } else if (has_plan) {
      data["fire"] = 0;
    }
    omniscope::plot(data);
    ++telemetry_count_;

    if (track_viz.target.has_value()) {
      auto markers = tools::viz::kalman_markers(*track_viz.target);
      if (!markers.empty()) {
        omniscope::plot_markers(markers);
      }
    }
#endif

    // 4. 图像去重 + 强校验 frame_id + 强制 clone() + 位姿一致重投影。
    if (track_viz.ref.frame_id == 0 || track_viz.ref.frame_id == last_processed_frame_id_) {
      return;
    }
    last_processed_frame_id_ = track_viz.ref.frame_id;

    const auto img_handle = image_bus_.at(to_ts(track_viz.ref.timestamp));
    if (
      !img_handle.has_value() || !(*img_handle) ||
      static_cast<std::uint64_t>((*img_handle)->id) != track_viz.ref.frame_id ||
      (*img_handle)->img.empty()) {
      ++viz_drop_count_;
      return;
    }

    cv::Mat canvas = (*img_handle)->img.clone();
    for (const auto & armor : track_viz.armors) {
      tools::draw_points(canvas, armor.points, {255, 255, 0}, 1);
    }
    if (solver_ && track_viz.target.has_value()) {
      solver_->set_R_gimbal2world(track_viz.q_imu);
      const auto & target = *track_viz.target;
      for (const auto & xyza : target.armor_xyza_list()) {
        auto points =
          solver_->reproject_armor(xyza.head<3>(), xyza[3], target.armor_type, target.name);
        tools::draw_points(canvas, points, {0, 255, 0});
      }
      // 规划红框新鲜度校验（同 steady_clock 域差值 < 100ms）。
      if (has_plan && plan_viz.control && plan_viz.aim_debug.valid) {
        const auto dt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             plan_viz.timestamp - track_viz.ref.timestamp)
                             .count();
        if (std::abs(dt_ms) < 100) {
          auto points = solver_->reproject_armor(
            plan_viz.aim_debug.xyza.head<3>(), plan_viz.aim_debug.xyza[3], target.armor_type,
            target.name);
          tools::draw_points(canvas, points, {0, 0, 255});
        }
      }
    }

#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::plot_image(canvas, {{"name", "reprojection"}});
#endif
    last_drawn_frame_id_ = track_viz.ref.frame_id;
    ++drawn_count_;
  }
};

}  // namespace modules
