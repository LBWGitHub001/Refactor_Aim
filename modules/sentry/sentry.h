#pragma once

#include "modules/sentry/perception/process.hpp"
#include "modules/uart/topics.hpp"

namespace modules::perception
{
/// 只消费已完成检测的帧，命令通过 TacT 端口送往串口模块。
template <typename App>
struct SentryModule : tact::Module<
                        App, tact::InputTrigger<ArmorObservations>,
                        tact::InPort<ArmorFrame, ArmorObservations>, CommandOutput>
{
  using Base = tact::Module<
    App, tact::InputTrigger<ArmorObservations>, tact::InPort<ArmorFrame, ArmorObservations>,
    CommandOutput>;
  using typename Base::Port;
  explicit SentryModule(App & app) : Base(app), process(*this) {}
  SentryProcess<SentryModule> process;

  void run() override;

  void send_command(const io::Command & command)
  {
    this->Port::template send<AimCommand>(gimbal_command(command));
  }
};
}  // namespace modules::perception

#include "sentry.cpp"
