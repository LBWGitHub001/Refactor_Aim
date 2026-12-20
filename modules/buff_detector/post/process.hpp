#pragma once

#include "methods/detector/buff/buff_detector.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

template <typename App>
struct BuffDetector;

/// 解码关键点并关联旋转中心。候选历史只属于当前检测模块。
template <typename App>
struct BuffPostProcess : tact::Process<BuffDetector<App>>
{
  using Base = tact::Process<BuffDetector<App>>;

  auto_buff::BuffPostProcessor processor;

  /// @param parent 父检测 Module
  explicit BuffPostProcess(BuffDetector<App> & parent) : Base(parent) {}

  /// 把原始张量变成能量机关观测帧。空候选得到空 `rune`，跟踪器仍按新帧推进。
  ///
  /// @param image 本帧图像和采集时刻
  /// @param raw `BuffYOLOProcess::apply` 的输出
  /// @return 带图像时刻的观测；未命中时 `rune` 为空
  BuffFrame apply(ImageFrame image, const auto_buff::YOLO11_BUFF::Inference & raw)
  {
    auto candidates = auto_buff::YOLO11_BUFF::decode(raw, image.img);
    auto rune = processor.assemble(image.img, candidates);
    return {std::move(image), std::move(rune)};
  }
};

}  // namespace modules
