#pragma once

#include "modules/armor_detector/post/process.hpp"
#include "modules/armor_detector/yolo/process.hpp"
#include "modules/tact.hpp"
#include "modules/detector/frame.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 输入触发：新图像到了就跑检测 Process，再发送给选板模块。
template <typename App>
struct ArmorDetector : tact::Module<
                         App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
                         tact::OutPort<ArmorFrame, DetToTarget>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
    tact::OutPort<ArmorFrame, DetToTarget>>;
  using typename Base::Port;

  ArmorYOLOProcess<App> yolo;
  ArmorPostProcess<ArmorDetector> post;

  /// @param parent 装配根
  explicit ArmorDetector(App & parent) : Base(parent), yolo(*this), post(*this) {}

  void run() override;
};

}  // namespace modules

#include "armor_detector.cpp"
