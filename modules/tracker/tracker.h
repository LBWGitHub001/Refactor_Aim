#pragma once

#include <Eigen/Geometry>
#include <chrono>
#include <utility>

#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/tracker/tracking/process.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 检测结果触发跟踪。规划画点走第二条 InPort，不当门铃。
template <typename App, typename Policy>
struct TrackerModule
: tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::InPort<AimDebug, PlanToDraw>, tact::OutPort<TrackFrame, TrackToPlan>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::InPort<AimDebug, PlanToDraw>, tact::OutPort<TrackFrame, TrackToPlan>>;
  using typename Base::Port;

  TrackingProcess<App, Policy> process;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit TrackerModule(App & parent) : Base(parent), process(*this) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->Port::template send<TrackToPlan>(std::move(frame)); }

  void run() override;
};

}  // namespace modules

#include "tracker.cpp"
