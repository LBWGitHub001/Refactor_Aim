#include "modules/buff_tracker/buff_tracker.h"

namespace modules
{
void BuffTracker::run()
{
  const BuffFrame * frame = this->template get<"BuffObservations">();
  if (frame == nullptr) {
    return;
  }
  auto command = process.apply(*frame);
  if (command.has_value()) {
    this->template send<"AimCommand">(std::move(*command));
  }
}
}  // namespace modules
