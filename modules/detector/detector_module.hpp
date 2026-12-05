#ifndef MODULES_DETECTOR_DETECTOR_MODULE_HPP
#define MODULES_DETECTOR_DETECTOR_MODULE_HPP

#include <memory>

#ifdef AUTO_AIM_WITH_INFER
#include "tasks/auto_aim/yolo.hpp"
#endif
#include "modules/topics.hpp"
#include "modules/tact.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 输入触发：新图像到了就跑检测，再覆盖发给跟踪。
template <typename App>
struct DetectorModule : tact::Module<
                          App,
                          tact::InputTrigger<CamToDet>,
                          tact::InPort<types::ImageFrame, CamToDet>,
                          tact::OutPort<ArmorFrame, DetToTrack>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<CamToDet>,
    tact::InPort<types::ImageFrame, CamToDet>,
    tact::OutPort<ArmorFrame, DetToTrack>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::DetectParams, DetectParamsTopic>;

  ParamsBus::ReadOnly params_;

  explicit DetectorModule(App & parent) : Base(parent) {}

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

  void run() override
  {
    const types::ImageFrame * frame = this->Port::template get<CamToDet>();
    if (frame == nullptr) {
      return;
    }
    ArmorFrame out;
    out.image = *frame;
#ifdef AUTO_AIM_WITH_INFER
    if (yolo_ != nullptr && !frame->img.empty()) {
      out.armors = yolo_->detect(frame->img, frame->id);
    }
#endif
#ifdef AUTO_AIM_WITH_OMNISCOPE
    if (!frame->img.empty()) {
      omniscope::plot_image(frame->img, {{"name", "detect"}});
    }
#endif
    this->Port::template send<DetToTrack>(std::move(out));
  }

 private:
#ifdef AUTO_AIM_WITH_INFER
  std::unique_ptr<auto_aim::YOLO> yolo_;
#endif
};

}  // namespace modules

#endif  // MODULES_DETECTOR_DETECTOR_MODULE_HPP
