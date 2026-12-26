#include "modules/planner/planner.h"

#include <chrono>
#include <cmath>

namespace modules
{
void PlannerModule::init()
{
  this->InitBus(plan_viz_bus_);
  tact::ParamReader reader;
  this->initParam(reader);
  const double hz = param_or<double>(reader.value(), "control_send_hz", 500.0);
  set_send_rate_hz(hz);
}

void PlannerModule::run()
{
  const auto plan_ts = std::chrono::steady_clock::now();
  const TrackFrame * in = this->template get<"TrackedTarget">();
  static const TrackFrame empty;
  PlanTick tick = plan.apply(in ? *in : empty, plan_ts);
  if (std::abs(plan.planner_params.control_send_hz - applied_send_hz_) > 1e-6) {
    set_send_rate_hz(plan.planner_params.control_send_hz);
  }
  if (tick.viz.has_value() && plan_viz_bus_.bound()) {
    plan_viz_bus_.put(to_ts(plan_ts), std::move(*tick.viz));
  }
  if (tick.command.has_value()) {
    this->template send<"AimCommand">(std::move(*tick.command));
  }
}
}  // namespace modules
