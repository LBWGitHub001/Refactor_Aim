#pragma once

#include "modules/buff_detector/post/process.hpp"
#include "modules/buff_detector/yolo/process.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像触发：同线程先推理再后处理，把能量机关帧交给跟踪。
template <typename App>
struct BuffDetector : tact::Module<
                        App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
                        tact::OutPort<BuffFrame, BuffToTrack>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
    tact::OutPort<BuffFrame, BuffToTrack>>;
  using typename Base::Port;

  BuffYOLOProcess<App> yolo;
  BuffPostProcess<App> post;

  /// @param parent 装配根
  explicit BuffDetector(App & parent) : Base(parent), yolo(*this), post(*this) {}

  void run() override;
};

}  // namespace modules

#include "buff_detector.cpp"
