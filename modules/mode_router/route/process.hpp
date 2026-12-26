#pragma once

#include "Driver/serial_bus/protocol.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct ModeRouterModule;

/// 按当前云台模式判定主相机帧投递给装甲板自瞄还是能量机关。
struct RouteProcess : tact::Process<ModeRouterModule>
{
  using Base = tact::Process<ModeRouterModule>;

  tact::GlobalRead<io::GimbalState, "GimbalPose"> gimbal;

  /// @param parent 父路由 Module
  explicit RouteProcess(ModeRouterModule & parent);

  void init() override;

  bool is_buff_mode() const
  {
    const auto * gs = gimbal.latest();
    if (gs == nullptr) return false;
    return gs->mode == io::GimbalMode::SMALL_BUFF || gs->mode == io::GimbalMode::BIG_BUFF;
  }
};

}  // namespace modules
