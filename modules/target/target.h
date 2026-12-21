#pragma once

#include "modules/target/select/process.hpp"

namespace modules
{
/// 向跟踪器交付已排序候选板。空帧同样转发，保证丢失计数随帧推进。
struct TargetModule
: tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    tact::OutPort<ArmorFrame, "SelectedArmors">>
{
  using Base = tact::Module<
    Host, tact::Listen<"ArmorObservations">, tact::InPort<ArmorFrame, "ArmorObservations">,
    tact::OutPort<ArmorFrame, "SelectedArmors">>;
  explicit TargetModule(Host & app) : Base(app), select(*this) {}
  SelectProcess select;

  void run() override;
};
}  // namespace modules

#include "target.cpp"
