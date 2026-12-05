#ifndef MODULES_BUFF_DETECTOR_MODULE_HPP
#define MODULES_BUFF_DETECTOR_MODULE_HPP

#include <atomic>
#include <string>
#include <utility>

#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

namespace modules
{

template <typename App>
struct BuffDetectorModule : tact::Module<
                              App,
                              tact::InputTrigger<SwitchToBuff>,
                              tact::InPort<types::ImageFrame, SwitchToBuff>,
                              tact::OutPort<BuffObs, BuffDetToTrack>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<SwitchToBuff>,
    tact::InPort<types::ImageFrame, SwitchToBuff>,
    tact::OutPort<BuffObs, BuffDetToTrack>>;
  using typename Base::Port;

  std::atomic<int> runs{0};

  explicit BuffDetectorModule(App & parent, std::string = {}) : Base(parent) {}

  void run() override
  {
    const types::ImageFrame * frame = this->Port::template get<SwitchToBuff>();
    if (frame == nullptr) {
      return;
    }
    BuffObs out;
    out.id = frame->id;
    out.timestamp = frame->timestamp;
    out.visible = true;
    out.yaw = 0.4;
    out.pitch = 0.05;
    runs.fetch_add(1);
    this->Port::template send<BuffDetToTrack>(std::move(out));
  }
};

}  // namespace modules

#endif  // MODULES_BUFF_DETECTOR_MODULE_HPP
