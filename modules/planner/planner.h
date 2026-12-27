#pragma once

#include <chrono>
#include <utility>

#include "modules/planner/plan/process.hpp"
#include "modules/planner/precise_timer.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 固定 500Hz 高精双频调度（PreciseTimer<2000>：steady_clock 绝对 deadline + 末段 150us 自旋）：
/// 按 `mpc_solve_hz` 执行完整 k-skip MPC 与遥测，其余高频拍沿 MPC 轨迹插值并轻量刷新 aim 与开火门控。
/// 命令默认走 `AimCommand`（多管线仲裁时可自定义 `CmdTopic`，如 `"ArmorCommand"`），
/// 调试快照写入 `PlanViz` GSM，不在本线程写串口。
template <tact::FixedString CmdTopic = "AimCommand">
struct PlannerModule
: tact::Module<
    Host, PreciseTimer<2000>, tact::InPort<TrackFrame, "TrackedTarget">,
    tact::OutPort<io::GimbalCommand, CmdTopic>>
{
  using Base = tact::Module<
    Host, PreciseTimer<2000>, tact::InPort<TrackFrame, "TrackedTarget">,
    tact::OutPort<io::GimbalCommand, CmdTopic>>;

  PlanProcess<PlannerModule> plan;
  tact::GlobalWrite<PlanVizFrame, "PlanViz"> plan_viz_bus_;

  explicit PlannerModule(Host & parent) : Base(parent), plan(*this) {}

  void init() override { this->InitBus(plan_viz_bus_); }

  void run() override
  {
    const auto plan_ts = std::chrono::steady_clock::now();
    const TrackFrame * in = this->template get<"TrackedTarget">();
    static const TrackFrame empty{};
    PlanTick tick = plan.apply(in ? *in : empty, plan_ts);
    if (tick.viz.has_value() && plan_viz_bus_.bound()) {
      plan_viz_bus_.put(to_ts(plan_ts), std::move(*tick.viz));
    }
    if (tick.command.has_value()) {
      this->template send<CmdTopic>(std::move(*tick.command));
    }
  }
};

}  // namespace modules
