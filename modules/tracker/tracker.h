#pragma once

#include <chrono>
#include <list>
#include <optional>
#include <utility>

#include <Eigen/Geometry>

#include "modules/tracker/kalman/process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/tracker/pnp/process.hpp"
#include "modules/detector/frame.hpp"

#ifdef AUTO_AIM_WITH_ALGO
#include "methods/tracker/kalman_markers.hpp"
#include "tools/img_tools.hpp"
#endif
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 接收候选板，根据当前跟踪身份解算 PnP，然后执行预测与校正。
/// 规划画点走第二条 InPort，不当门铃。姿态从 GimbalStateMemory `at(图像时刻)` 取。
template <typename App>
struct TrackerModule
: tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::InPort<AimDebug, PlanToDraw>, tact::OutPort<TrackFrame, TrackToPlan>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<TargetToTrack>, tact::InPort<ArmorFrame, TargetToTrack>,
    tact::InPort<AimDebug, PlanToDraw>, tact::OutPort<TrackFrame, TrackToPlan>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using GimbalBus = tact::GlobalBus<io::GimbalState, GimbalStateTopic>;

  GimbalBus::ReadOnly gimbal_state_;
  PnpProcess<App> pnp;
  KalmanProcess<App> kalman;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit TrackerModule(App & parent) : Base(parent), pnp(*this), kalman(*this) {}

  void init() override { CREATE_GLOBAL_BUS(gimbal_state_); }

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame) { this->Port::template send<TrackToPlan>(std::move(frame)); }

  void run() override;
};

}  // namespace modules

#include "tracker.cpp"
