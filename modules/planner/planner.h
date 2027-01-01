#pragma once

#include <chrono>
#include <optional>
#include <utility>

#include "modules/memory/serial_samples.hpp"
#include "modules/planner/fire/process.hpp"
#include "modules/planner/precise_timer.hpp"
#include "modules/planner/solve/process.hpp"
#include "modules/planner/telemetry/process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 固定 500Hz 高精双频调度（PreciseTimer<2000>：steady_clock 绝对 deadline + 末段 150us 自旋）。
/// 内部按方案 A 解耦为 3 个同线程 Process，经 LSM `"PlannerState"` 单写多读共享状态：
///   solve (LocalRW) -> fire (LocalRead) -> telemetry (LocalRead)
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

  PlannerSolveProcess<PlannerModule> solve;
  PlannerFireProcess<PlannerModule> fire;
  PlannerTelemetryProcess<PlannerModule> telemetry;
  SerialSamples samples;
  tact::GlobalWrite<PlanVizFrame, "PlanViz"> plan_viz_bus_;

  explicit PlannerModule(Host & parent)
  : Base(parent), solve(*this), fire(*this), telemetry(*this)
  {
  }

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(plan_viz_bus_);
  }

  void run() override
  {
    const auto plan_ts = std::chrono::steady_clock::now();
    const TrackFrame * in = this->template get<"TrackedTarget">();
    static const TrackFrame empty{};
    const auto * current = samples.gimbal.latest();
    const auto gs = current ? std::optional<io::GimbalState>(*current) : std::nullopt;

    const auto solved = solve.apply(in ? *in : empty, gs, plan_ts);
    auto fired = gs.has_value() ? fire.apply(solved, *gs) : FireOutput{};
    if (auto viz = telemetry.apply(solved, gs, fired.fire, solve.mpc_period_s, plan_ts);
        viz.has_value() && plan_viz_bus_.bound()) {
      plan_viz_bus_.put(to_ts(plan_ts), std::move(*viz));
    }
    if (fired.command.has_value()) {
      this->template send<CmdTopic>(std::move(*fired.command));
    }
  }
};

}  // namespace modules
