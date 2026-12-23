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
/// 从 `ParamsInitial` 剥离，确保 `ParamModule` 与 `DebugVizModule` 共享清晰的初始化生命周期，
/// 非调试实车应用可按需裁剪。
template <typename App>
struct DebugInitial : tact::Initial<App>
{
  using Base = tact::Initial<App>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus::ReadOnly table_;

  explicit DebugInitial(App & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_OMNISCOPE)
    omniscope::init(assemble_logger(table_.value()));
#endif
  }
};

}  // namespace modules

#endif  // MODULES_DEBUG_VIZ_INITIAL_HPP
