#ifndef MODULES_DETECTOR_DETECT_PROCESS_HPP
#define MODULES_DETECTOR_DETECT_PROCESS_HPP

#include <list>
#include <memory>

#ifdef AUTO_AIM_WITH_INFER
#include "tasks/auto_aim/yolo.hpp"
#endif
#include <opencv2/core.hpp>

#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tasks/auto_aim/armor.hpp"

namespace modules
{

template <typename App>
struct DetectorModule;

/// 检测过程。挂在 DetectorModule 上，没有端口和框架线程。
template <typename App>
struct DetectProcess : tact::Process<DetectorModule<App>>
{
  using Base = tact::Process<DetectorModule<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::DetectParams, DetectParamsTopic>;

  ParamsBus::ReadOnly params_;

  /// @param parent 父检测 Module
  explicit DetectProcess(DetectorModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
#ifdef AUTO_AIM_WITH_INFER
    // `none` 给流水线测试用：只转发图像，不加载模型。
    if (params_.value().yolo_name != "none") {
      yolo_ = std::make_unique<auto_aim::YOLO>(params_.value(), false);
    }
#endif
  }

  /// 对一帧做检测。
  ///
  /// @param img 相机图像，可为空
  /// @param frame_id 帧号，转给 YOLO
  /// @return 装甲板列表；没有模型或空图则空
  std::list<auto_aim::Armor> apply(const cv::Mat & img, int frame_id)
  {
#ifdef AUTO_AIM_WITH_INFER
    if (yolo_ != nullptr && !img.empty()) {
      return yolo_->detect(img, frame_id);
    }
#endif
    (void)img;
    (void)frame_id;
    return {};
  }

 private:
#ifdef AUTO_AIM_WITH_INFER
  std::unique_ptr<auto_aim::YOLO> yolo_;
#endif
};

}  // namespace modules

#endif  // MODULES_DETECTOR_DETECT_PROCESS_HPP
