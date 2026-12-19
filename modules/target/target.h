#pragma once

#include "modules/target/select/process.hpp"

namespace modules
{
/// 向跟踪器交付已排序候选板。空帧同样转发，保证丢失计数随帧推进。
template <typename App>
struct TargetModule : tact::Module<
                        App, tact::InputTrigger<DetToTarget>, tact::InPort<ArmorFrame, DetToTarget>,
                        tact::OutPort<ArmorFrame, TargetToTrack>>
{
  using Base = tact::Module<
    App, tact::InputTrigger<DetToTarget>, tact::InPort<ArmorFrame, DetToTarget>,
    tact::OutPort<ArmorFrame, TargetToTrack>>;
  using typename Base::Port;
  explicit TargetModule(App & app) : Base(app), select(*this) {}
  SelectProcess<App> select;

  void run() override;
};
}  // namespace modules

#include "target.cpp"
