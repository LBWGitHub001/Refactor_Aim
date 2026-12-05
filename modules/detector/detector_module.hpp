#ifndef MODULES_DETECTOR_DETECTOR_MODULE_HPP
#define MODULES_DETECTOR_DETECTOR_MODULE_HPP

#include "detect_process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 输入触发：新图像到了就跑检测 Process，再覆盖发给跟踪。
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

  DetectProcess<App> detect;

  /// @param parent 装配根
  explicit DetectorModule(App & parent) : Base(parent), detect(*this) {}

  void run() override
  {
    const types::ImageFrame * frame = this->Port::template get<CamToDet>();
    if (frame == nullptr) {
      return;
    }
    ArmorFrame out;
    out.image = *frame;
    out.armors = detect.apply(frame->img, frame->id);
#ifdef AUTO_AIM_WITH_OMNISCOPE
    if (!frame->img.empty()) {
      omniscope::plot_image(frame->img, {{"name", "detect"}});
    }
#endif
    this->Port::template send<DetToTrack>(std::move(out));
  }
};

}  // namespace modules

#endif  // MODULES_DETECTOR_DETECTOR_MODULE_HPP
