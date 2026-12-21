#pragma once

// 由 planner.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

namespace modules
{
template <typename Policy>
void PlannerModule<Policy>::run()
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
