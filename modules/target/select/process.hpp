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

template <typename App>
struct TargetModule;

/// 排序和滤色只依赖本帧及选板参数，不跨线程读取 Tracker 的可变状态。
template <typename App>
struct SelectProcess : tact::Process<TargetModule<App>>
{
  using Base = tact::Process<TargetModule<App>>;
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
