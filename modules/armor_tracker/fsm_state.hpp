#ifndef MODULES_ARMOR_TRACKER_FSM_STATE_HPP
#define MODULES_ARMOR_TRACKER_FSM_STATE_HPP

#include <string>

namespace modules
{

/// ArmorTracker 模块内有限状态机当前值（经由 TacT LocalBus 共享）。
struct TrackerFsmState
{
  std::string state = "lost";
  std::string pre_state = "lost";
};

}  // namespace modules

#endif  // MODULES_ARMOR_TRACKER_FSM_STATE_HPP
