#pragma once

#include "modules/armor_detector/post/process.hpp"
#include "modules/armor_detector/yolo/process.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像帧引用触发：从 GSM 按时间戳取原图，同线程先推理再后处理，把轻量观测帧交给跟踪。
template <typename App>
struct ArmorDetector : tact::Module<
                         App, tact::InputTrigger<CamToDet>, tact::InPort<FrameRef, CamToDet>,
                         tact::OutPort<ArmorFrame, DetToTrack>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<FrameRef, CamToDet>,
    tact::OutPort<ArmorFrame, DetToTrack>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using ImageBus = tact::GlobalBus<ImageFrame, ImageFrameTopic>;

  ImageBus::ReadOnly image_bus_;
  ArmorYOLOProcess<App> yolo;
  ArmorPostProcess<App> post;

  /// @param parent 装配根
  explicit ArmorDetector(App & parent) : Base(parent), yolo(*this), post(*this) {}

  void init() override;
  void run() override;
};

}  // namespace modules

#include "armor_detector.cpp"
