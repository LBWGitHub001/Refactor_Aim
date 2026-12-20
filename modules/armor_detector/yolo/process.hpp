#pragma once

#include <memory>
#include <opencv2/core.hpp>

#include "methods/detector/yolo.hpp"
#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

template <typename App>
struct ArmorDetector;

/// 预处理和推理。挂在 ArmorDetector 上，没有端口和框架线程。
///
/// `yolo_name` 为 `none` 时不建模型，输出空张量，仍向下游发当前帧。
template <typename App>
struct ArmorYOLOProcess : tact::Process<ArmorDetector<App>>
{
  using Base = tact::Process<ArmorDetector<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::DetectParams, DetectParamsTopic>;

  ParamsBus::ReadOnly params;
  std::unique_ptr<auto_aim::YOLO> model;

  /// @param parent 父检测 Module
  explicit ArmorYOLOProcess(ArmorDetector<App> & parent) : Base(parent) {}

  void init() override { CREATE_GLOBAL_BUS(params); }

  /// 对一帧图像做推理。空图或未启用推理时返回空结果。
  ///
  /// @param img 当前帧图像
  /// @return 模型原始张量；未推理时各字段为空
  auto_aim::ArmorInference apply(const cv::Mat & img)
  {
#ifdef AUTO_AIM_WITH_INFER
    if (img.empty() || params.value().yolo_name == "none") {
      return {};
    }
    if (!model) {
      model = std::make_unique<auto_aim::YOLO>(params.value(), false);
    }
    return model->infer(img);
#else
    (void)img;
    return {};
#endif
  }
};

}  // namespace modules
