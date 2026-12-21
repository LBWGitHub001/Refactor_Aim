#pragma once

// 由 buff_tracker.h 包含。不要再包含该头文件：Clangd 把头文件当主 TU 时会重复定义。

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
