#pragma once

#include <cstdint>

#include "methods/params/target_params.hpp"
#include "methods/target/target.hpp"
#include "modules/detector/frame.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

template <typename App, typename Policy>
struct ArmorTracker;

/// 选板与滤色过程：从原独立 TargetModule 降级为 ArmorTracker 内部前置 Process，
/// 消除多余跨线程队列与线程切换，空观测帧原样透传以推进跟踪丢失计数。
template <typename App, typename Policy>
struct SelectProcess : tact::Process<ArmorTracker<App, Policy>>
{
  using Base = tact::Process<ArmorTracker<App, Policy>>;
  using Base::Base;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus::ReadOnly table;
  TargetParams target;
  std::uint64_t generation = ~std::uint64_t{0};

  void init() override
  {
    CREATE_GLOBAL_BUS(table);
    target = assemble_target(table.value());
    generation = table.value().generation();
  }

  ArmorFrame apply(ArmorFrame frame)
  {
    if (table.value().advanced(generation)) {
      target = assemble_target(table.value());
    }
    auto_aim::Target::rank(frame.armors, target.enemy);
    return frame;
  }
};

}  // namespace modules
