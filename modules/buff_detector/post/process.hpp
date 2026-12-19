#pragma once

#include <memory>
#include <string>
#include <utility>

#include "methods/detector/buff/buff_detector.hpp"
#include "modules/detector/buff_frame.hpp"
#include "modules/tact.hpp"
#include "methods/params/model_params.hpp"

namespace modules
{
template <typename App>
struct BuffDetector;
/// 解码关键点并关联旋转中心，历史只属于当前检测模块。
template <typename App>
struct BuffPostProcess : tact::Process<BuffDetector<App>>
{
  using tact::Process<BuffDetector<App>>::Process;
  auto_buff::BuffPostProcessor processor;

  BuffFrame apply(ImageFrame image, const auto_buff::YOLO11_BUFF::Inference & raw)
  {
    auto candidates = auto_buff::YOLO11_BUFF::decode(raw, image.img);
    auto rune = processor.assemble(image.img, candidates);
    return {std::move(image), std::move(rune)};
  }
};
}  // namespace modules
