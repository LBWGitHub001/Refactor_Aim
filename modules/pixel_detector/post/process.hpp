#pragma once

#include <list>

#include "methods/detector/yolo.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct PixelArmorDetector;

/// 按本帧模型规则解码、NMS，并可选地做传统视觉角点修正。
struct PixelArmorPostProcess : tact::Process<PixelArmorDetector>
{
  using Base = tact::Process<PixelArmorDetector>;

  explicit PixelArmorPostProcess(PixelArmorDetector & parent) : Base(parent) {}

  std::list<auto_aim::Armor> apply(
    auto_aim::YOLO * model, auto_aim::ArmorInference result, int frame_id) const
  {
#ifdef AUTO_AIM_WITH_INFER
    if (model == nullptr) {
      return {};
    }
    return model->postprocess(result, frame_id);
#else
    (void)model;
    (void)result;
    (void)frame_id;
    return {};
#endif
  }
};

}  // namespace modules
