#pragma once

#include "modules/buff_detector/post/process.hpp"
#include "modules/buff_detector/yolo/process.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像帧引用触发：从 GSM 按时间戳取原图，同线程先推理再后处理，把能量机关帧交给跟踪。
template <typename App>
struct BuffDetector : tact::Module<
                        App, tact::InputTrigger<CamToDet>, tact::InPort<FrameRef, CamToDet>,
                        tact::OutPort<BuffFrame, BuffToTrack>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<FrameRef, CamToDet>,
    tact::OutPort<BuffFrame, BuffToTrack>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using ImageBus = tact::GlobalBus<ImageFrame, ImageFrameTopic>;

  ImageBus::ReadOnly image_bus_;
  BuffYOLOProcess<App> yolo;
  BuffPostProcess<App> post;

  /// @param parent 装配根
  explicit BuffDetector(App & parent) : Base(parent), yolo(*this), post(*this) {}

  void init() override;
  void run() override;
};

}  // namespace modules

#include "buff_detector.cpp"
