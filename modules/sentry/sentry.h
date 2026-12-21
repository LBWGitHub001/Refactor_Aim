#pragma once

#include "devices/navigation/navigation_device.hpp"
#include "devices/usb_camera/usb_camera_device.hpp"
#include "modules/sentry/perception/process.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules::perception
{
/// 只消费已完成检测的帧，命令通过 TacT 端口送往串口模块。
struct SentryModule : tact::Module<
                        Host, tact::Listen<"ArmorObservations">,
                        tact::InPort<ArmorFrame, "ArmorObservations">, CommandOutput>
{
  using Base = tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    CommandOutput>;

  UsbCameraDevice & usbcam1_;
  UsbCameraDevice & usbcam2_;
  UsbCameraDevice & usbcam3_;
  UsbCameraDevice & usbcam4_;
  NavigationDevice & navigation_;
  SentryProcess<SentryModule> process;

  /// @param app 装配根
  /// @param usbcam1 设备名 `video0` 的 USB 相机
  /// @param usbcam2 设备名 `video2` 的 USB 相机
  /// @param usbcam3 设备名 `video4` 的 USB 相机
  /// @param usbcam4 设备名 `video6` 的 USB 相机
  /// @param navigation ROS 导航桥
  explicit SentryModule(
    Host & app, UsbCameraDevice & usbcam1, UsbCameraDevice & usbcam2,
    UsbCameraDevice & usbcam3, UsbCameraDevice & usbcam4,
    NavigationDevice & navigation)
  : Base(app),
    usbcam1_(usbcam1),
    usbcam2_(usbcam2),
    usbcam3_(usbcam3),
    usbcam4_(usbcam4),
    navigation_(navigation),
    process(*this)
  {
  }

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
