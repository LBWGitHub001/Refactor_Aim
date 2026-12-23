#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>

#include "methods/tracker/solver.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/img_tools.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

namespace modules
{

template <typename App>
struct DebugVizModule;

/// 调试渲染与遥测过程：挂在 DebugVizModule 上，遵循 4 条画图正确性约束。
template <typename App>
struct RenderProcess : tact::Process<DebugVizModule<App>>
{
  using Base = tact::Process<DebugVizModule<App>>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;
  using ImageBus = tact::GlobalBus<ImageFrame, ImageFrameTopic>;
  using TrackVizBus = tact::GlobalBus<TrackVizFrame, TrackVizTopic>;
  using PlanVizBus = tact::GlobalBus<PlanVizFrame, PlanVizTopic>;

  TableBus::ReadOnly table_;
  ImageBus::ReadOnly image_bus_;
  TrackVizBus::ReadOnly track_viz_bus_;
  PlanVizBus::ReadOnly plan_viz_bus_;

  std::unique_ptr<auto_aim::Solver> solver_;
  auto_aim::TrackParams track_params_;
  std::uint64_t generation_ = ~std::uint64_t{0};
  uint64_t last_drawn_frame_id_ = 0;
  uint64_t viz_drop_count_ = 0;

  explicit RenderProcess(DebugVizModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
    CREATE_GLOBAL_BUS(image_bus_);
    CREATE_GLOBAL_BUS(track_viz_bus_);
    CREATE_GLOBAL_BUS(plan_viz_bus_);
    track_params_ = assemble_track(table_.value());
    generation_ = table_.value().generation();
    solver_ = std::make_unique<auto_aim::Solver>(track_params_);
  }

  void apply()
  {
#ifdef AUTO_AIM_WITH_OMNISCOPE
    if (table_.value().advanced(generation_)) {
      track_params_ = assemble_track(table_.value());
      if (solver_) {
        solver_->apply_params(track_params_);
      }
    }

    // 1. 以 TrackVizTopic 为唯一时间锚点（零拷贝共享所有权句柄）。
    const auto track_handle = track_viz_bus_.latest_handle();
    if (!track_handle) {
      return;
    }
    const TrackVizFrame & track_viz = **track_handle;

    // 2. 读取最新 PlanVizFrame（零拷贝共享所有权句柄）。
    const auto plan_handle = plan_viz_bus_.latest_handle();
    const bool has_plan = plan_handle.has_value();
    const PlanVizFrame empty_plan{};
    const PlanVizFrame & plan_viz = has_plan ? **plan_handle : empty_plan;

    // 3. 标量遥测单次上报（含 camera_fps、yp_error、EKF 状态）。
    nlohmann::json data;
    data["camera_fps"] = track_viz.ref.camera_fps;
    data["viz_drop_count"] = viz_drop_count_;
    if (has_plan) {
      data["fire"] = plan_viz.fire ? 1 : 0;
      data["yp_error_yaw"] = plan_viz.yp_error[0];
      data["yp_error_pitch"] = plan_viz.yp_error[1];
      data["yp_error"] = std::hypot(plan_viz.yp_error[0], plan_viz.yp_error[1]);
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
      }
    }
    omniscope::plot(data);

    if (track_viz.target.has_value()) {
      omniscope::plot_markers(tools::viz::kalman_markers(*track_viz.target));
    }

    // 4. 图像去重 + 强校验 frame_id + 强制 clone() + 位姿一致重投影。
    if (track_viz.ref.frame_id == 0 || track_viz.ref.frame_id == last_drawn_frame_id_) {
      return;
    }
    const auto img_handle = image_bus_.at(tact::to_ts(track_viz.ref.timestamp));
    if (!img_handle.has_value() || (*img_handle)->id != track_viz.ref.frame_id ||
        (*img_handle)->img.empty()) {
      ++viz_drop_count_;
      return;
    }

    cv::Mat canvas = (*img_handle)->img.clone();
    if (solver_ && track_viz.target.has_value()) {
      solver_->set_R_gimbal2world(track_viz.R_gimbal2world);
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

    omniscope::plot_image(canvas, {{"name", "reprojection"}});
    last_drawn_frame_id_ = track_viz.ref.frame_id;
#endif
  }
};

}  // namespace modules
