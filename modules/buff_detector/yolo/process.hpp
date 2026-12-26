#pragma once

#include <memory>
#include <opencv2/core.hpp>

#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
#include "methods/detector/buff/buff_detector.hpp"
#else
namespace auto_buff
{
class YOLO11_BUFF
{
public:
  struct Inference
  {};
};
}  // namespace auto_buff
#endif
#include "methods/params/model_params.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 预处理和推理。挂在检测 Module 上，没有端口和框架线程。
///
/// 首次收到有效图像时加载模型，导出组件树不依赖推理设备。
/// 模型路径只读一次，运行期不热切换。
template <typename Parent>
struct BuffYOLOProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

  tact::ParamReader params;
  BuffModelParams model_params;
  std::unique_ptr<auto_buff::YOLO11_BUFF> model;

  /// @param parent 父检测 Module
  explicit BuffYOLOProcess(Parent & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params);
    model_params = assemble_buff_model(params.value());
  }

  /// 对一帧图像做推理。空图返回空张量，仍向下游发当前帧。
  auto_buff::YOLO11_BUFF::Inference apply(const cv::Mat & img)
  {
#ifdef AUTO_AIM_WITH_BUFF_RUNTIME
    if (img.empty()) {
      return {};
    }
    if (!model) {
      model = std::make_unique<auto_buff::YOLO11_BUFF>(model_params.path);
    }
    return model->infer(img);
#else
    (void)img;
    return {};
#endif
  }
};

}  // namespace modules
