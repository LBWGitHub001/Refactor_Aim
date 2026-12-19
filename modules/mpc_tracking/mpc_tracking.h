#pragma once

#include "modules/mpc_tracking/tracking/process.hpp"

namespace modules
{
/// 仅检测结果触发跟踪，投影反馈按需读取。
template <typename App, typename Policy>
struct MpcTracking
: tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::OutPort<TrackingSample, TrackingOutput>, tact::InPort<Eigen::Vector4d, ProjectionOutput>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::OutPort<TrackingSample, TrackingOutput>, tact::InPort<Eigen::Vector4d, ProjectionOutput>>;
  using typename Base::Port;
  explicit MpcTracking(App & app) : Base(app), process(*this) {}

  TrackingProcess<MpcTracking, Policy> process;

  void run() override;
};
}  // namespace modules

#include "mpc_tracking.cpp"
