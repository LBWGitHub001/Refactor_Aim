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

  void apply(const io::GimbalCommand & command)
  {
    this->parent().send_command(command);
  }
};
}  // namespace modules
