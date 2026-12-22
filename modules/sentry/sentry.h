#pragma once

#include "devices/navigation/navigation_device.hpp"
#include "devices/usb_camera/multi_usb_camera_device.hpp"
#include "modules/sentry/perception/process.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules::perception
{
/// 只消费已完成检测的帧，命令通过 TacT 端口送往串口模块。
struct SentryModule : tact::Module<
                        Host, tact::Listen<"ArmorObservations">,
                        tact::InPort<ArmorFrame, "ArmorObservations">, CommandOutput,
                        tact::Depends<MultiUsbCameraDevice, NavigationDevice>>
{
  using Base = tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    CommandOutput, tact::Depends<MultiUsbCameraDevice, NavigationDevice>>;

  SentryProcess<SentryModule> process;

  explicit SentryModule(Host & app) : Base(app), process(*this) {}

  /// 从 Device 取出外设指针，再交给 Process 建算法对象。
  void init() override;

  void run() override;

  void send_command(const io::Command & command)
  {
    this->template send<"AimCommand">(gimbal_command(command));
  }
};
}  // namespace modules::perception

#include "sentry.cpp"
