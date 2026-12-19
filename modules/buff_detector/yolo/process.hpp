#pragma once

#include <memory>
#include <string>
#include <utility>

#include "shared/detector/buff/buff_detector.hpp"
#include "shared/detector/buff_frame.hpp"
#include "shared/tact.hpp"
#include "shared/params/model_params.hpp"

namespace modules
{
template <typename App>
struct BuffDetector;

/// 首次收到有效图像时加载模型，导出组件树不依赖推理设备。
template <typename App>
struct BuffYOLOProcess : tact::Process<BuffDetector<App>>
{
  using tact::Process<BuffDetector<App>>::Process;
  std::unique_ptr<auto_buff::YOLO11_BUFF> model;

  using typename tact::Process<BuffDetector<App>>::GlobalAccess;
  tact::GlobalBus<BuffModelParams, BuffModelTopic>::ReadOnly params;
  void init() override { CREATE_GLOBAL_BUS(params); }

  auto_buff::YOLO11_BUFF::Inference apply(const cv::Mat & image)
  {
    if (image.empty()) return {};
    if (!model) model = std::make_unique<auto_buff::YOLO11_BUFF>(params.value().path);
    return model->infer(image);
  }
};
}  // namespace modules
