#ifndef MODULES_DETECTOR_ARMOR_PROCESSES_HPP
#define MODULES_DETECTOR_ARMOR_PROCESSES_HPP

#include <list>
#include <memory>

#include "modules/detector/yolo.hpp"
#include <opencv2/core.hpp>

#include "modules/tact.hpp"
#include "modules/detector/frame.hpp"
#include "modules/armor.hpp"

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
#endif  // MODULES_DETECTOR_ARMOR_PROCESSES_HPP
