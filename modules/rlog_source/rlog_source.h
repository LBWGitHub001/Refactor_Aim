#pragma once

#include <utility>

#include "modules/camera/frame.hpp"
#include "modules/rlog_source/replay/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 离线 `.rlog` 数据源模块：按时间戳顺序向 `GimbalPose`、`ChassisState`、`RefereeState`、`ImageFrame`
/// GSM 以及 `"RawImage"` OutPort 发布数据，供原始自瞄链路离线调试复现。
struct RlogSource
: tact::Module<Host, tact::SelfTrigger, tact::OutPort<ImageFrame, "RawImage">>
{
  using Base = tact::Module<Host, tact::SelfTrigger, tact::OutPort<ImageFrame, "RawImage">>;

  RlogReplayProcess replay;

  explicit RlogSource(Host & parent) : Base(parent), replay(*this) {}

  explicit RlogSource(Host & parent, RlogReplayOptions opts) : Base(parent), replay(*this)
  {
    replay.options = std::move(opts);
  }

  RlogReplayStats stats() const { return replay.stats(); }

  void init() override;
  void run() override;
};

}  // namespace modules
