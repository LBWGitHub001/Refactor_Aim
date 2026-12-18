#pragma once

#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"
#include "modules/target/target.hpp"
#include "modules/target/target_params.hpp"

namespace modules
{

template <typename App>
struct TargetModule;

/// 排序和滤色只依赖本帧及选板参数，不跨线程读取 Tracker 的可变状态。
template <typename App>
struct SelectProcess : tact::Process<TargetModule<App>>
{
  using Base = tact::Process<TargetModule<App>>;
  using Base::Base;
  using typename Base::GlobalAccess;
  tact::GlobalBus<TargetParams, TargetParamsTopic>::ReadOnly params;

  void init() override { CREATE_GLOBAL_BUS(params); }

  ArmorFrame apply(ArmorFrame frame) const
  {
    auto_aim::Target::rank(frame.armors, params.value().enemy);
    return frame;
  }
};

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

  void run() override
  {
    if (const auto * frame = this->Port::template get<DetToTarget>()) {
      this->Port::template send<TargetToTrack>(select.apply(*frame));
    }
  }
};
}  // namespace modules
