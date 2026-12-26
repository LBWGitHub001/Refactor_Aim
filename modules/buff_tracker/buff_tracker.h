#pragma once

#include <utility>

#include "modules/buff_tracker/tracking/process.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 检测结果触发跟踪。命令默认走 `AimCommand`（多管线仲裁时可自定义 `CmdTopic`，如 `"BuffCommand"`），
/// 不在本线程写串口。
template <tact::FixedString CmdTopic = "AimCommand">
struct BuffTracker
: tact::Module<
    Host, tact::Listen<"BuffObservations">, tact::InPort<BuffFrame, "BuffObservations">,
    tact::OutPort<io::GimbalCommand, CmdTopic>>
{
  using Base = tact::Module<
    Host, tact::Listen<"BuffObservations">, tact::InPort<BuffFrame, "BuffObservations">,
    tact::OutPort<io::GimbalCommand, CmdTopic>>;

  BuffTrackingProcess<BuffTracker> process;

  /// @param parent 装配根
  explicit BuffTracker(Host & parent) : Base(parent), process(*this) {}

  void run() override
  {
    const BuffFrame * frame = this->template get<"BuffObservations">();
    if (frame == nullptr) {
      return;
    }
    auto command = process.apply(*frame);
    if (command.has_value()) {
      this->template send<CmdTopic>(std::move(*command));
    }
  }
};

}  // namespace modules
