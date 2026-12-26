#pragma once

#include "devices/usb_camera/multi_usb_camera_device.hpp"
#include "modules/omni_nav/bridge/process.hpp"
#include "modules/tact.hpp"
#include "tact/trigger/timer.hpp"

namespace modules
{

/// 哨兵全向感知与导航通信旁路模块：无热路径端口，仅挂接 4 路 USB 相机与导航转接桥。
struct OmniNavModule : tact::Module<Host, tact::Timer<20>, tact::Depends<MultiUsbCameraDevice>>
{
  using Base = tact::Module<Host, tact::Timer<20>, tact::Depends<MultiUsbCameraDevice>>;

  OmniBridgeProcess bridge;

  /// @param parent 装配根
  explicit OmniNavModule(Host & parent) : Base(parent), bridge(*this) {}

  void init() override;
  void run() override;
};

}  // namespace modules
