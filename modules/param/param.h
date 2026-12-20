#pragma once

#include "modules/param/tune/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 运行期参数调节。无业务端口，只轮询 OmniScope 并写回 `ParamTable`。
///
/// YAML 建表由 `ParamsInitial` 在启动时 `publish`。本模块不能增删键。
template <typename App>
struct ParamModule : tact::Module<App, tact::Timer<50>>
{
  using Base = tact::Module<App, tact::Timer<50>>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  TableBus * table = nullptr;
  TuneProcess<ParamModule> tune;

  /// @param parent 装配根，声明顺序在 `ParamsInitial` 之后
  explicit ParamModule(App & parent) : Base(parent), tune(*this) {}

  void init() override { CREATE_GLOBAL_BUS(table); }

  void run() override { tune.apply(); }
};

}  // namespace modules

#include "param.cpp"
