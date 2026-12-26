#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <utility>

#include "modules/pixel_auto_aim/topics.hpp"
#include "modules/pixel_tracker/filter/process.hpp"
#include "modules/pixel_tracker/tracking/process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// 【待测试】纯 2D 像素域 EKF 跟踪模块：输出标准 TrackFrame 到 TrackedTarget，
/// 并写 TrackViz GSM，实现下游 PlannerModule / UartTxModule / DebugVizModule 零修改复用。
struct PixelArmorTracker
: tact::Module<
    Host, tact::Listen<"PixelArmorObservations">,
    tact::InPort<PixelArmorFrame, "PixelArmorObservations">,
    tact::OutPort<TrackFrame, "TrackedTarget">>
{
  using Base = tact::Module<
    Host, tact::Listen<"PixelArmorObservations">,
    tact::InPort<PixelArmorFrame, "PixelArmorObservations">,
    tact::OutPort<TrackFrame, "TrackedTarget">>;

  PixelFilterProcess filter;
  PixelTrackingProcess tracker;
  tact::GlobalWrite<TrackVizFrame, "TrackViz"> track_viz_bus_;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  explicit PixelArmorTracker(Host & parent) : Base(parent), filter(*this), tracker(*this) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->template send<"TrackedTarget">(std::move(frame)); }

  void init() override;
  void run() override;
};

}  // namespace modules
