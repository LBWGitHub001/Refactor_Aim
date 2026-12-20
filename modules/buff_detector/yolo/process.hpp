#pragma once

#include <memory>
#include <opencv2/core.hpp>

#include "methods/detector/buff/buff_detector.hpp"
#include "methods/params/model_params.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

template <typename App>
struct BuffDetector;

/// 预处理和推理。挂在 BuffDetector 上，没有端口和框架线程。
///
/// 首次收到有效图像时加载模型，导出组件树不依赖推理设备。
/// 模型路径只读一次，运行期不热切换。
template <typename App>
struct BuffYOLOProcess : tact::Process<BuffDetector<App>>
{
  using Base = tact::Process<BuffDetector<App>>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus::ReadOnly table;
  BuffModelParams model_params;
  std::unique_ptr<auto_buff::YOLO11_BUFF> model;

  /// @param parent 父检测 Module
  explicit BuffYOLOProcess(BuffDetector<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(table);
    model_params = assemble_buff_model(table.value());
  }

  /// 对一帧图像做推理。空图返回空张量，仍向下游发当前帧。
  ///
  /// @param img 当前帧图像
  /// @return 模型原始张量；空图时各字段为空
  auto_buff::YOLO11_BUFF::Inference apply(const cv::Mat & img)
  {
    if (img.empty()) {
      return {};
    }
    if (!model) {
      model = std::make_unique<auto_buff::YOLO11_BUFF>(model_params.path);
    }
    return model->infer(img);
  }
};

}  // namespace modules
