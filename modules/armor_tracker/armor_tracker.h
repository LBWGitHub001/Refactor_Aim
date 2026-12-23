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

/// 检测结果触发：同线程先执行 SelectProcess 滤色排序，再执行 ArmorTrackingProcess 跟踪。
/// 调试快照写入 `TrackVizTopic`（GSM），彻底剥离可视化与反向端口。
template <typename App, typename Policy>
struct ArmorTracker
: tact::Module<
    App, tact::InputTrigger<DetToTrack>, tact::InPort<ArmorFrame, DetToTrack>,
    tact::OutPort<TrackFrame, TrackToPlan>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<DetToTrack>, tact::InPort<ArmorFrame, DetToTrack>,
    tact::OutPort<TrackFrame, TrackToPlan>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using TrackVizBus = tact::GlobalBus<TrackVizFrame, TrackVizTopic>;

  SelectProcess<App, Policy> select;
  ArmorTrackingProcess<App, Policy> process;
  TrackVizBus::WriteOnly track_viz_bus_;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit ArmorTracker(App & parent) : Base(parent), select(*this), process(*this) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->Port::template send<TrackToPlan>(std::move(frame)); }

  void init() override;
  void run() override;
};

}  // namespace modules

#include "armor_tracker.cpp"
