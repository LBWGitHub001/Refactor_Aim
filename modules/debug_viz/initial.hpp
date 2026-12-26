#ifndef MODULES_DEBUG_VIZ_INITIAL_HPP
#define MODULES_DEBUG_VIZ_INITIAL_HPP

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>

#include "modules/params/assemble.hpp"
#endif
#include "modules/params/param_table.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 独立的 OmniScope 调试遥测初始化组件。
/// 注意：`modules::Parameters::init()` 已调用 `omniscope::init(...)`，
/// 不要与 `modules::Parameters` 同时挂载，以免重复初始化。
struct DebugInitial : tact::Initial<Host>
{
  using Base = tact::Initial<Host>;

  tact::ParamReader params_;

  explicit DebugInitial(Host & parent) : Base(parent) {}

  void init() override
  {
    this->initParam(params_);
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(params_.value()));
#endif
  }
};

}  // namespace modules

#endif  // MODULES_DEBUG_VIZ_INITIAL_HPP
