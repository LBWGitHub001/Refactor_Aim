#pragma once

#include <utility>

#include "modules/buff_detector/post/process.hpp"
#include "modules/buff_detector/yolo/process.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像触发：同线程先推理再后处理，把能量机关帧交给跟踪。
/// 支持自定义输入 Topic（默认 `"RawImage"`，多管线路由时可传 `"BuffImage"`）。
template <tact::FixedString InTopic = "RawImage">
struct BuffDetector
: tact::Module<
    Host, tact::Listen<InTopic>, tact::InPort<ImageFrame, InTopic>,
    tact::OutPort<BuffFrame, "BuffObservations">>
{
  using Base = tact::Module<
    Host, tact::Listen<InTopic>, tact::InPort<ImageFrame, InTopic>,
    tact::OutPort<BuffFrame, "BuffObservations">>;

  BuffYOLOProcess<BuffDetector> yolo;
  BuffPostProcess<BuffDetector> post;

  /// @param parent 装配根
  explicit BuffDetector(Host & parent) : Base(parent), yolo(*this), post(*this) {}

  void run() override
  {
    const ImageFrame * frame = this->template get<InTopic>();
    if (frame == nullptr) {
      return;
    }
    auto raw = yolo.apply(frame->img);
    this->template send<"BuffObservations">(post.apply(*frame, raw));
  }
};

}  // namespace modules
