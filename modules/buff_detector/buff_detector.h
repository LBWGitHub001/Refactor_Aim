#pragma once

#include "modules/buff_detector/post/process.hpp"
#include "modules/buff_detector/yolo/process.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像触发：同线程先推理再后处理，把能量机关帧交给跟踪。
struct BuffDetector : tact::Module<
                        Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
                        tact::OutPort<BuffFrame, "BuffObservations">>
{
  using Base = tact::Module<
    Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
    tact::OutPort<BuffFrame, "BuffObservations">>;

  BuffYOLOProcess yolo;
  BuffPostProcess post;

  /// @param parent 装配根
  explicit BuffDetector(Host & parent) : Base(parent), yolo(*this), post(*this) {}

  void run() override;
};

}  // namespace modules

#include "buff_detector.cpp"
