#ifndef MODULES_ARMOR_TRACKER_FSM_STATE_HPP
#define MODULES_ARMOR_TRACKER_FSM_STATE_HPP

#include <cstdint>
#include <string_view>

namespace modules
{

enum class TrackerFsm : std::uint8_t
{
  Lost = 0,
  Detecting,
  Tracking,
  TempLost,
};

constexpr std::string_view to_string(TrackerFsm s) noexcept
{
  switch (s) {
    case TrackerFsm::Lost:
      return "lost";
    case TrackerFsm::Detecting:
      return "detecting";
    case TrackerFsm::Tracking:
      return "tracking";
    case TrackerFsm::TempLost:
      return "temp_lost";
  }
  return "lost";
}

/// ArmorTracker 模块内有限状态机当前值（经由 TacT LocalBus 共享）。
struct TrackerFsmState
{
  TrackerFsm state = TrackerFsm::Lost;
  TrackerFsm pre_state = TrackerFsm::Lost;
};

}  // namespace modules

#endif  // MODULES_ARMOR_TRACKER_FSM_STATE_HPP
