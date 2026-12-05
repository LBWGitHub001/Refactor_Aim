#ifndef MODULES_OMNI_DET_MODULE_HPP
#define MODULES_OMNI_DET_MODULE_HPP

#include <atomic>
#include <string>
#include <utility>

#include "modules/bus_util.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/image_frame.hpp"

namespace modules
{

/// USB 图 → 装甲板列表，写入 GlobalBus 给 Tracker 选板。Kalman 看不见本模块。
template <typename App, typename InTopic, typename BusTopic, int Id>
struct OmniDetModule : tact::Module<
                         App,
                         tact::InputTrigger<InTopic>,
                         tact::InPort<types::ImageFrame, InTopic>>
{
  using Base =
    tact::Module<App, tact::InputTrigger<InTopic>, tact::InPort<types::ImageFrame, InTopic>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;

  tact::GlobalBus<OmniArmorList, BusTopic> * result = nullptr;
  std::atomic<int> runs{0};
  std::atomic<bool> inject_valid{false};
  std::atomic<double> inject_dyaw{0.3};
  std::atomic<double> inject_dpitch{0.05};

  explicit OmniDetModule(App & parent, std::string = {}) : Base(parent) {}

  void init() override { CREATE_GLOBAL_BUS(result); }

  void run() override
  {
    const types::ImageFrame * frame = this->Port::template get<InTopic>();
    if (frame == nullptr) {
      return;
    }
    OmniArmorList out;
    out.source = Id;
    out.valid = inject_valid.load() || frame->armor_visible;
    out.delta_yaw = inject_dyaw.load();
    out.delta_pitch = inject_dpitch.load();
    runs.fetch_add(1);
    put_latest(result, out);
  }
};

}  // namespace modules

#endif  // MODULES_OMNI_DET_MODULE_HPP
