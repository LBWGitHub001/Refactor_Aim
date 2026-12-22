#pragma once

#include <cstdint>

#include "methods/params/target_params.hpp"
#include "methods/target/target.hpp"
#include "modules/armor_tracker/fsm_state.hpp"
#include "modules/detector/frame.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// 排序和滤色只依赖本帧及选板参数，不跨线程读取 Tracker 的可变状态。
template <typename Parent>
struct SelectProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;
  using Base::Base;

  tact::LocalRead<TrackerFsmState, "TrackerState"> fsm_state;
  tact::ParamReader params;
  TargetParams target;
  std::uint64_t generation = ~std::uint64_t{0};

  void init() override
  {
    this->InitBus(fsm_state);
    this->initParam(params);
    target = assemble_target(params.value());
    generation = params.value().generation();
  }

  ArmorFrame apply(ArmorFrame frame)
  {
    if (params.value().advanced(generation)) {
      target = assemble_target(params.value());
    }
    auto_aim::Target::rank(frame.armors, target.enemy);
    return frame;
  }
};

}  // namespace modules
