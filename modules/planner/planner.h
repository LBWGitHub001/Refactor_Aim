#pragma once

#include "modules/planner/plan/process.hpp"
#include "modules/planner/rate_timer.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 可配置双频调度（RateTimer，默认 500Hz）：按 `mpc_solve_hz` 执行完整 k-skip MPC 与遥测，
/// 其余高频拍沿 MPC 轨迹插值并轻量刷新 aim 与实时开火门控。
/// 命令走 `AimCommand`，画点走 `AimDebugTopic`，不在本线程写串口。
struct PlannerModule : tact::Module<
                         Host, RateTimer, tact::InPort<TrackFrame, "TrackedTarget">,
                         tact::OutPort<AimDebug, "AimDebug">, CommandOutput>
{
  using Base = tact::Module<
    Host, RateTimer, tact::InPort<TrackFrame, "TrackedTarget">,
    tact::OutPort<AimDebug, "AimDebug">, CommandOutput>;

  PlanProcess plan;

  explicit PlannerModule(Host & parent) : Base(parent), plan(*this) {}

  void set_send_rate_hz(double hz)
  {
    this->RateTimer::set_rate_hz(hz);
    applied_send_hz_ = this->RateTimer::rate_hz();
  }

  double send_rate_hz() const { return this->RateTimer::rate_hz(); }

  void init() override;
  void run() override;

private:
  double applied_send_hz_ = 0.0;
};

}  // namespace modules
