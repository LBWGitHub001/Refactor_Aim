#include "modules/planner/planner.h"

namespace modules
{
void PlannerModule::run()
{
  const TrackFrame * in = this->template get<"TrackedTarget">();
  static const TrackFrame empty;
  PlanTick tick = plan.apply(in ? *in : empty);
  this->template send<"AimDebug">(std::move(tick.debug));
  if (tick.command.has_value()) {
    this->template send<"AimCommand">(std::move(*tick.command));
  }
}
}  // namespace modules
