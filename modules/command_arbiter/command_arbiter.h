#pragma once

#include "Driver/serial_bus/protocol.hpp"
#include "modules/command_arbiter/arbiter/process.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"
#include "tact/trigger/timer.hpp"

namespace modules
{

/// 命令仲裁节点：按当前云台模式从 `ArmorCommand` 或 `BuffCommand` 消费新帧并送至 `AimCommand`。
struct CommandArbiterModule
: tact::Module<
    Host, tact::Timer<2>, tact::InPort<io::GimbalCommand, "ArmorCommand">,
    tact::InPort<io::GimbalCommand, "BuffCommand">, CommandOutput>
{
  using Base = tact::Module<
    Host, tact::Timer<2>, tact::InPort<io::GimbalCommand, "ArmorCommand">,
    tact::InPort<io::GimbalCommand, "BuffCommand">, CommandOutput>;

  ArbiterProcess arbiter;

  /// @param parent 装配根
  explicit CommandArbiterModule(Host & parent) : Base(parent), arbiter(*this) {}

  void run() override;
};

}  // namespace modules
