#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <utility>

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

/// 选板结果触发跟踪。规划画点走第二条 InPort，不当门铃。
template <typename App, typename Policy>
struct ArmorTracker
: tact::Module<
    App, tact::InputTrigger<SelectedArmors>, tact::InPort<ArmorFrame, SelectedArmors>,
    tact::InPort<AimDebug, tact::Topic<"AimDebug">>, tact::OutPort<TrackFrame, TrackedTarget>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<SelectedArmors>, tact::InPort<ArmorFrame, SelectedArmors>,
    tact::InPort<AimDebug, tact::Topic<"AimDebug">>, tact::OutPort<TrackFrame, TrackedTarget>>;
  using typename Base::Port;

  ArmorTrackingProcess<App, Policy> process;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit ArmorTracker(App & parent) : Base(parent), process(*this) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->Port::template send<TrackedTarget>(std::move(frame)); }

  void run() override;
};

}  // namespace modules

#include "armor_tracker.cpp"
