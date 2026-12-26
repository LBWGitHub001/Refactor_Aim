#pragma once

#include "modules/camera/frame.hpp"
#include "modules/mode_router/route/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 模式分发节点：零拷贝转发 `RawImage` 至 `ArmorImage` 或 `BuffImage`。
struct ModeRouterModule
: tact::Module<
    Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
    tact::OutPort<ImageFrame, "ArmorImage">, tact::OutPort<ImageFrame, "BuffImage">>
{
  using Base = tact::Module<
    Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
    tact::OutPort<ImageFrame, "ArmorImage">, tact::OutPort<ImageFrame, "BuffImage">>;

  RouteProcess route;

  /// @param parent 装配根
  explicit ModeRouterModule(Host & parent) : Base(parent), route(*this) {}

  void run() override;
};

}  // namespace modules
