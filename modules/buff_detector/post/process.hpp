#pragma once

#include <utility>

#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
#include "methods/detector/buff/buff_detector.hpp"
#endif
#include "modules/buff_detector/yolo/process.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 解码关键点并关联旋转中心。候选历史只属于当前检测模块。
template <typename Parent>
struct BuffPostProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
  auto_buff::BuffPostProcessor processor;
#endif

  /// @param parent 父检测 Module
  explicit BuffPostProcess(Parent & parent) : Base(parent) {}

  /// 把原始张量变成能量机关观测帧。空候选得到空 `rune`，跟踪器仍按新帧推进。
  BuffFrame apply(ImageFrame image, const auto_buff::YOLO11_BUFF::Inference & raw)
  {
#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
    auto candidates = auto_buff::YOLO11_BUFF::decode(raw, image.img);
    auto rune = processor.assemble(image.img, candidates);
    return {std::move(image), std::move(rune)};
#else
    (void)raw;
    return {std::move(image), std::nullopt};
#endif
  }
};

}  // namespace modules
