#pragma once

#include "modules/buff_detector/yolo/process.hpp"
#include "modules/buff_detector/post/process.hpp"

namespace modules
{
/// 同一线程串行执行两个阶段，跨模块只传递完整的观测帧。
template <typename App>
struct BuffDetector : tact::Module<
                        App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
                        tact::OutPort<BuffFrame, BuffToTrack>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
    tact::OutPort<BuffFrame, BuffToTrack>>;
  using typename Base::Port;
  explicit BuffDetector(App & app) : Base(app), yolo(*this), post(*this) {}
  BuffYOLOProcess<App> yolo;
  BuffPostProcess<App> post;

  void run() override;
};
}  // namespace modules

#include "buff_detector.cpp"
