#pragma once

#include <list>
#include <memory>

#include "methods/detector/yolo.hpp"
#include <opencv2/core.hpp>

#include "modules/tact.hpp"
#include "modules/detector/frame.hpp"
#include "methods/armor.hpp"

namespace modules
{
/// 同线程借用本帧模型的解析规则，执行解码、NMS 和可选的传统视觉修正。
template <typename Parent>
struct ArmorPostProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;

  std::list<auto_aim::Armor> apply(
    auto_aim::YOLO * model, auto_aim::ArmorInference result, int frame_id) const
  {
#ifdef AUTO_AIM_WITH_INFER
    if (model) return model->postprocess(result, frame_id);
#else
    (void)model;
    (void)result;
    (void)frame_id;
#endif
    return {};
  }
};
}  // namespace modules
