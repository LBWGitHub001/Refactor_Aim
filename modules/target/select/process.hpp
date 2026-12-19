#pragma once

#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "methods/target/target.hpp"
#include "methods/params/target_params.hpp"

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
}  // namespace modules
