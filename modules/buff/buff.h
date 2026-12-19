#pragma once

#include "modules/buff/tracking/process.hpp"

namespace modules::buff
{
/// 只消费已完成检测的帧，命令通过 TacT 端口送往串口模块。
template <typename App>
struct BuffModule
: tact::Module<
    App, tact::InputTrigger<BuffToTrack>, tact::InPort<BuffFrame, BuffToTrack>, CommandOutput>
{
  using Base = tact::Module<
    App, tact::InputTrigger<BuffToTrack>, tact::InPort<BuffFrame, BuffToTrack>, CommandOutput>;
  using typename Base::Port;
  explicit BuffModule(App & app) : Base(app), process(*this) {}
  BuffProcess<BuffModule> process;

  void run() override;

  void send_command(io::GimbalCommand command)
  {
    this->Port::template send<PlanToUart>(std::move(command));
  }
};
}  // namespace modules::buff

#include "buff.cpp"
