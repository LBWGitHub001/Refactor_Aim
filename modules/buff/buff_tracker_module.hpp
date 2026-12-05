#ifndef MODULES_BUFF_TRACKER_MODULE_HPP
#define MODULES_BUFF_TRACKER_MODULE_HPP

#include <atomic>
#include <string>
#include <utility>

#include "modules/topics.hpp"
#include "tact/tact.hpp"

namespace modules
{

template <typename App>
struct BuffTrackerModule : tact::Module<
                             App,
                             tact::InputTrigger<BuffDetToTrack>,
                             tact::InPort<BuffObs, BuffDetToTrack>,
                             tact::OutPort<CommandPacket, BuffToUart>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<BuffDetToTrack>,
    tact::InPort<BuffObs, BuffDetToTrack>,
    tact::OutPort<CommandPacket, BuffToUart>>;
  using typename Base::Port;

  std::atomic<int> runs{0};

  explicit BuffTrackerModule(App & parent, std::string = {}) : Base(parent) {}

  void run() override
  {
    const BuffObs * in = this->Port::template get<BuffDetToTrack>();
    if (in == nullptr) {
      return;
    }
    CommandPacket out;
    out.frame_id = in->id;
    out.seq = ++seq_;
    out.cmd.control = in->visible;
    out.cmd.shoot = in->visible;
    out.cmd.yaw = in->yaw;
    out.cmd.pitch = in->pitch;
    runs.fetch_add(1);
    this->Port::template send<BuffToUart>(std::move(out));
  }

 private:
  std::uint64_t seq_ = 0;
};

}  // namespace modules

#endif  // MODULES_BUFF_TRACKER_MODULE_HPP
