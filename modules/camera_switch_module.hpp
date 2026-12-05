#ifndef MODULES_CAMERA_SWITCH_MODULE_HPP
#define MODULES_CAMERA_SWITCH_MODULE_HPP

#include <atomic>
#include <cstdint>

#include "modules/bus_util.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"
#include "types/mode.hpp"

namespace modules
{

template <typename App>
struct CameraSwitchModule : tact::Module<
                              App,
                              tact::InputTrigger<CamToSwitch>,
                              tact::InPort<types::ImageFrame, CamToSwitch>,
                              tact::OutPort<types::ImageFrame, SwitchToRoute>,
                              tact::OutPort<tact::FanoutControl, RouteCtrl>,
                              tact::OutPort<tact::SelectorControl, CmdSelCtrl>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<CamToSwitch>,
    tact::InPort<types::ImageFrame, CamToSwitch>,
    tact::OutPort<types::ImageFrame, SwitchToRoute>,
    tact::OutPort<tact::FanoutControl, RouteCtrl>,
    tact::OutPort<tact::SelectorControl, CmdSelCtrl>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;

  tact::GlobalBus<types::Mode, ModeLatest> * mode_bus = nullptr;

  std::atomic<int> to_aim{0};
  std::atomic<int> to_buff{0};
  std::atomic<int> last_route{static_cast<int>(Route::None)};

  explicit CameraSwitchModule(App & parent) : Base(parent) {}

  void init() override { CREATE_GLOBAL_BUS(mode_bus); }

  void run() override
  {
    const types::ImageFrame * frame = this->Port::template get<CamToSwitch>();
    if (frame == nullptr) {
      return;
    }
    const types::Mode mode = get_latest(mode_bus).value_or(types::idle);
    const Route route = route_for(mode);
    if (route == Route::Aim) {
      to_aim.fetch_add(1);
    } else if (route == Route::Buff) {
      to_buff.fetch_add(1);
    }
    last_route.store(static_cast<int>(route));
    this->Port::template send<RouteCtrl>(tact::FanoutControl{mask_for(route)});
    this->Port::template send<CmdSelCtrl>(tact::SelectorControl{cmd_index_for(route)});
    this->Port::template send<SwitchToRoute>(this->Port::template handle<CamToSwitch>());
    this->parent().image_route.run();
  }
};

}  // namespace modules

#endif  // MODULES_CAMERA_SWITCH_MODULE_HPP
