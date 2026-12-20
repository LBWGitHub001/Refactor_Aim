#pragma once

#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>

#include "methods/detector/yolo.hpp"
#include "modules/detector/frame.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

template <typename App>
struct ArmorDetector;

/// 预处理和推理。挂在 ArmorDetector 上，没有端口和框架线程。
///
/// `yolo_name` 为 `none` 时不建模型，输出空张量，仍向下游发当前帧。
/// 模型路径只在首次加载时读取，运行期不热切换。
template <typename App>
struct ArmorYOLOProcess : tact::Process<ArmorDetector<App>>
{
  using Base = tact::Process<ArmorDetector<App>>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus::ReadOnly table;
  auto_aim::DetectParams detect;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::YOLO> model;

  /// @param parent 父检测 Module
  explicit ArmorYOLOProcess(ArmorDetector<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(table);
    detect = assemble_detect(table.value());
    generation = table.value().generation();
  }

  /// 对一帧图像做推理。空图或未启用推理时返回空结果。
  ///
  /// @param img 当前帧图像
  /// @return 模型原始张量；未推理时各字段为空
  auto_aim::ArmorInference apply(const cv::Mat & img)
  {
    if (table.value().advanced(generation)) {
      detect = assemble_detect(table.value());
    }
#ifdef AUTO_AIM_WITH_INFER
    if (img.empty() || detect.yolo_name == "none") {
      return {};
    }
    if (!model) {
      model = std::make_unique<auto_aim::YOLO>(detect, false);
    }
    return model->infer(img);
#else
    (void)img;
    return {};
#endif
  }
};

}  // namespace modules
