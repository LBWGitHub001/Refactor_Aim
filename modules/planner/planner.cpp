#include "modules/planner/planner.h"

#include <cmath>

namespace modules
{
void PlannerModule::init()
{
  tact::ParamReader reader;
  this->initParam(reader);
  const double hz = param_or<double>(reader.value(), "control_send_hz", 500.0);
  set_send_rate_hz(hz);
}

void PlannerModule::run()
{
  const TrackFrame * in = this->template get<"TrackedTarget">();
  static const TrackFrame empty;
  PlanTick tick = plan.apply(in ? *in : empty);
  if (std::abs(plan.planner_params.control_send_hz - applied_send_hz_) > 1e-6) {
    set_send_rate_hz(plan.planner_params.control_send_hz);
  }
  this->template send<"AimDebug">(std::move(tick.debug));
  if (tick.command.has_value()) {
    this->template send<"AimCommand">(std::move(*tick.command));
  }
}
}  // namespace modules
