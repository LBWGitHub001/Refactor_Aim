#pragma once

#include <cstdint>

#include "methods/params/target_params.hpp"
#include "methods/target/target.hpp"
#include "modules/detector/frame.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"

namespace modules
{

struct ArmorTracker;

/// 滤色与优先级排序只依赖本帧观测及配置参数，不读取跟踪可变状态。
struct FilterProcess : tact::Process<ArmorTracker>
{
  using Base = tact::Process<ArmorTracker>;

  tact::ParamReader params;
  TargetParams target;
  std::uint64_t generation = ~std::uint64_t{0};

  /// @param parent 父跟踪 Module
  explicit FilterProcess(ArmorTracker & parent) : Base(parent) {}

  void init() override
  {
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
