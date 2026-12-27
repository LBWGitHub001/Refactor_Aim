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
#include <omniscope/omniscope.hpp>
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

    // 3. 图像去重 + 强校验 frame_id + 强制 clone() + 位姿一致重投影。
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
