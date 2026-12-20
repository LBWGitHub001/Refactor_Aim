#pragma once

#include <list>

#include "methods/detector/yolo.hpp"
#include "modules/tact.hpp"

namespace modules
{

template <typename App>
struct ArmorDetector;

/// 按本帧模型规则解码、NMS，并可选地做传统视觉角点修正。
template <typename App>
struct ArmorPostProcess : tact::Process<ArmorDetector<App>>
{
  using Base = tact::Process<ArmorDetector<App>>;

  /// @param parent 父检测 Module
  explicit ArmorPostProcess(ArmorDetector<App> & parent) : Base(parent) {}

  /// 把原始张量变成装甲板列表。没有模型时本帧无观测。
  ///
  /// @param model 本帧推理使用的 YOLO；未加载时为空
  /// @param result `ArmorYOLOProcess::apply` 的输出
  /// @param frame_id 图像帧号，传给后处理做调试标记
  /// @return 解码后的装甲板；空张量得到空列表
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
