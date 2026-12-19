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

template <typename App>
struct ArmorDetector;

/// 检测过程。挂在 ArmorDetector 上，没有端口和框架线程。
template <typename App>
struct ArmorYOLOProcess : tact::Process<ArmorDetector<App>>
{
  using Base = tact::Process<ArmorDetector<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::DetectParams, DetectParamsTopic>;

  ParamsBus::ReadOnly params_;

  /// @param parent 父检测 Module
  explicit ArmorYOLOProcess(ArmorDetector<App> & parent) : Base(parent) {}

  void init() override { CREATE_GLOBAL_BUS(params_); }

  /// 空图、无模型及禁用推理的构建均输出空结果，仍向下游发送当前帧。
  auto_aim::ArmorInference apply(const cv::Mat & img)
  {
#ifdef AUTO_AIM_WITH_INFER
    if (!img.empty() && params_.value().yolo_name != "none") {
      if (!model) model = std::make_unique<auto_aim::YOLO>(params_.value(), false);
      return model->infer(img);
    }
#else
    (void)img;
#endif
    return {};
  }

  std::unique_ptr<auto_aim::YOLO> model;
};
}  // namespace modules
