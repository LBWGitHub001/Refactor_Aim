#pragma once

#include "modules/debug_viz/render/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 独立调试可视化模块（方案 B：Timer<33> + 0 Port + 3 ReadOnly GSM）。
/// 实车部署时不挂载本模块即可零端口冲突裁剪。
template <typename App>
struct DebugVizModule : tact::Module<App, tact::Timer<33>>
{
  using Base = tact::Module<App, tact::Timer<33>>;

  RenderProcess<App> render;

  explicit DebugVizModule(App & parent) : Base(parent), render(*this) {}

  void run() override;
};

}  // namespace modules

#include "debug_viz.cpp"
