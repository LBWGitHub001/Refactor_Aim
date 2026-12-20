#pragma once

#include "modules/armor_detector/post/process.hpp"
#include "modules/armor_detector/yolo/process.hpp"
#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 新图像触发：同线程先推理再后处理，把装甲板帧交给选板。
template <typename App>
struct ArmorDetector : tact::Module<
                         App, tact::InputTrigger<RawImage>, tact::InPort<ImageFrame, RawImage>,
                         tact::OutPort<ArmorFrame, ArmorObservations>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<RawImage>, tact::InPort<ImageFrame, RawImage>,
    tact::OutPort<ArmorFrame, ArmorObservations>>;
  using typename Base::Port;

  ArmorYOLOProcess<App> yolo;
  ArmorPostProcess<App> post;

  /// @param parent 装配根
  explicit ArmorDetector(App & parent) : Base(parent), yolo(*this), post(*this) {}

  void run() override;
};

}  // namespace modules

#include "armor_detector.cpp"
