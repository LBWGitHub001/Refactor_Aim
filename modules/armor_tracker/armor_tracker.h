#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <utility>

#include "modules/armor_tracker/select/process.hpp"
#include "modules/armor_tracker/tracking/process.hpp"
#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// 检测观测触发选板与跟踪。调试快照写入 `TrackViz` GSM。
struct ArmorTracker
: tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    tact::OutPort<TrackFrame, "TrackedTarget">>
{
  using Base = tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    tact::OutPort<TrackFrame, "TrackedTarget">>;

  SelectProcess<ArmorTracker> select;
  ArmorTrackingProcess process;
  tact::GlobalWrite<TrackVizFrame, "TrackViz"> track_viz_bus_;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit ArmorTracker(Host & parent) : Base(parent), select(*this), process(*this) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->template send<"TrackedTarget">(std::move(frame)); }

  void init() override;
  void run() override;
};

}  // namespace modules
