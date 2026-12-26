#pragma once

#include "Driver/serial_bus/protocol.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct CommandArbiterModule;

/// 按云台当前模式选择仲裁下发的控制指令通道。
struct ArbiterProcess : tact::Process<CommandArbiterModule>
{
  using Base = tact::Process<CommandArbiterModule>;

  tact::GlobalRead<io::GimbalState, "GimbalPose"> gimbal;

  /// @param parent 父仲裁 Module
  explicit ArbiterProcess(CommandArbiterModule & parent);

  void init() override;

  io::GimbalMode current_mode() const
  {
    const auto * gs = gimbal.latest();
    return gs != nullptr ? gs->mode : io::GimbalMode::AUTO_AIM;
  }
};

}  // namespace modules
