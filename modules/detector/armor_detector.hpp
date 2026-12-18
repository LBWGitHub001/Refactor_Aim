#ifndef MODULES_DETECTOR_ARMOR_DETECTOR_HPP
#define MODULES_DETECTOR_ARMOR_DETECTOR_HPP

#include "armor_processes.hpp"
#include "modules/tact.hpp"
#include "modules/detector/frame.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 输入触发：新图像到了就跑检测 Process，再发送给选板模块。
template <typename App>
struct ArmorDetector : tact::Module<
                         App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
                         tact::OutPort<ArmorFrame, DetToTarget>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<CamToDet>, tact::InPort<ImageFrame, CamToDet>,
    tact::OutPort<ArmorFrame, DetToTarget>>;
  using typename Base::Port;

  ArmorYOLOProcess<App> yolo;
  ArmorPostProcess<ArmorDetector> post;

  /// @param parent 装配根
  explicit ArmorDetector(App & parent) : Base(parent), yolo(*this), post(*this) {}

  void run() override
  {
    const ImageFrame * frame = this->Port::template get<CamToDet>();
    if (frame == nullptr) {
      return;
    }
    ArmorFrame out;
    out.image = *frame;
    auto raw = yolo.apply(frame->img);
    out.armors = post.apply(yolo.model.get(), std::move(raw), frame->id);
#ifdef AUTO_AIM_WITH_OMNISCOPE
    if (!frame->img.empty()) {
      omniscope::plot_image(frame->img, {{"name", "detect"}});
    }
#endif
    this->Port::template send<DetToTarget>(std::move(out));
  }
};

}  // namespace modules

#endif  // MODULES_DETECTOR_ARMOR_DETECTOR_HPP
