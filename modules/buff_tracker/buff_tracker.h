#pragma once

#include "modules/buff_tracker/tracking/process.hpp"
#include "modules/frame_pipeline.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 检测结果触发跟踪。命令走 `AimCommand`，不在本线程写串口。
template <typename App>
struct BuffTracker : tact::Module<
                       App, tact::InputTrigger<BuffObservations>,
                       tact::InPort<BuffFrame, BuffObservations>, CommandOutput>
{
  using Base = tact::Module<
    App, tact::InputTrigger<BuffObservations>, tact::InPort<BuffFrame, BuffObservations>,
    CommandOutput>;
  using typename Base::Port;

  BuffTrackingProcess<App> process;

  /// @param parent 装配根
  explicit BuffTracker(App & parent) : Base(parent), process(*this) {}

  void run() override;
};

}  // namespace modules

#include "buff_tracker.cpp"
