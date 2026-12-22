#pragma once

#include <mutex>

#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 串行发送规划命令，离线运行时将命令记录到所属模块。
template <typename Parent>
struct SendProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;

  /// @param command 规划给出的弧度命令
  void apply(const io::GimbalCommand & command)
  {
    auto & owner = this->parent();
    std::lock_guard<std::mutex> lock(owner.mu_);
    if (owner.stopping()) return;
    owner.last_sent_ = command;
#ifdef AUTO_AIM_WITH_IO
    if (owner.rx_->write_command(command)) return;
#endif
    // 仅离线测试保留有界发送历史，避免长时间运行不断增长。
    constexpr std::size_t kMaxSentLog = 128;
    if (owner.sent_.size() >= kMaxSentLog) {
      owner.sent_.erase(owner.sent_.begin());
    }
    owner.sent_.push_back(command);
  }
};

}  // namespace modules
