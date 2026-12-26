#pragma once

#include "modules/debug_viz/render/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 独立调试可视化模块（Timer<33> + 0 Port + 3 ReadOnly GSM）。
/// 实车部署时不挂载本模块即可零端口冲突裁剪。
struct DebugVizModule : tact::Module<Host, tact::Timer<33>>
{
  using Base = tact::Module<Host, tact::Timer<33>>;

  RenderProcess render;

  explicit DebugVizModule(Host & parent) : Base(parent), render(*this) {}

  void run() override;
};

}  // namespace modules
