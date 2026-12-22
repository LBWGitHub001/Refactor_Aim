#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <utility>

#include "modules/armor_tracker/select/process.hpp"
#include "modules/armor_tracker/tracking/process.hpp"
#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

namespace modules
{

/// 检测观测触发选板与跟踪。规划画点走第二条 InPort，不当门铃。
template <typename Policy>
struct ArmorTracker
: tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    tact::InPort<AimDebug, "AimDebug">, tact::OutPort<TrackFrame, "TrackedTarget">>
{
  using Base = tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    tact::InPort<AimDebug, "AimDebug">, tact::OutPort<TrackFrame, "TrackedTarget">>;

  SelectProcess<ArmorTracker> select;
  ArmorTrackingProcess<Policy> process;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit ArmorTracker(Host & parent) : Base(parent), select(*this), process(*this) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->template send<"TrackedTarget">(std::move(frame)); }

  void run() override;
};

}  // namespace modules

#include "armor_tracker.cpp"
