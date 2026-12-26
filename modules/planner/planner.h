#pragma once

#include <chrono>
#include <cmath>
#include <utility>

#include "modules/planner/plan/process.hpp"
#include "modules/planner/rate_timer.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 可配置双频调度（RateTimer，默认 500Hz）：按 `mpc_solve_hz` 执行完整 k-skip MPC 与遥测，
/// 其余高频拍沿 MPC 轨迹插值并轻量刷新 aim 与实时开火门控。
/// 命令默认走 `AimCommand`（多管线仲裁时可自定义 `CmdTopic`，如 `"ArmorCommand"`），
/// 调试快照写入 `PlanViz` GSM，不在本线程写串口。
template <tact::FixedString CmdTopic = "AimCommand">
struct PlannerModule
: tact::Module<
    Host, RateTimer, tact::InPort<TrackFrame, "TrackedTarget">,
    tact::OutPort<io::GimbalCommand, CmdTopic>>
{
  using Base = tact::Module<
    Host, RateTimer, tact::InPort<TrackFrame, "TrackedTarget">,
    tact::OutPort<io::GimbalCommand, CmdTopic>>;

  PlanProcess<PlannerModule> plan;
  tact::GlobalWrite<PlanVizFrame, "PlanViz"> plan_viz_bus_;

  explicit PlannerModule(Host & parent) : Base(parent), plan(*this) {}

  void set_send_rate_hz(double hz)
  {
    this->RateTimer::set_rate_hz(hz);
    applied_send_hz_ = this->RateTimer::rate_hz();
  }

  double send_rate_hz() const { return this->RateTimer::rate_hz(); }

  void init() override
  {
    this->InitBus(plan_viz_bus_);
    tact::ParamReader reader;
    this->initParam(reader);
    const double hz = param_or<double>(reader.value(), "control_send_hz", 500.0);
    set_send_rate_hz(hz);
  }

  void run() override
  {
    const auto plan_ts = std::chrono::steady_clock::now();
    const TrackFrame * in = this->template get<"TrackedTarget">();
    static const TrackFrame empty{};
    PlanTick tick = plan.apply(in ? *in : empty, plan_ts);
    if (std::abs(plan.planner_params.control_send_hz - applied_send_hz_) > 1e-6) {
      set_send_rate_hz(plan.planner_params.control_send_hz);
    }
    if (tick.viz.has_value() && plan_viz_bus_.bound()) {
      plan_viz_bus_.put(to_ts(plan_ts), std::move(*tick.viz));
    }
    if (tick.command.has_value()) {
      this->template send<CmdTopic>(std::move(*tick.command));
    }
  }

private:
  double applied_send_hz_ = 0.0;
};

}  // namespace modules
