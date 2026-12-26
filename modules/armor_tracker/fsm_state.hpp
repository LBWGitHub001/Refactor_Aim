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

/// ArmorTracker 模块内有限状态机全部状态（经由 TacT LocalBus `"TrackerState"` 唯一维护与共享）。
struct TrackerFsmState
{
  TrackerFsm state = TrackerFsm::Lost;
  TrackerFsm pre_state = TrackerFsm::Lost;
  int detect_count = 0;
  int detect_miss_count = 0;
  int temp_lost_count = 0;

  void reset() noexcept
  {
    state = TrackerFsm::Lost;
    detect_count = 0;
    detect_miss_count = 0;
    temp_lost_count = 0;
  }

  /// @return 由活动状态退回 `Lost` 时返回 true，供调用方清理兜底连胜状态
  bool advance(bool found, int min_detect, int max_temp_lost) noexcept
  {
    switch (state) {
      case TrackerFsm::Lost:
        if (!found) return false;
        state = TrackerFsm::Detecting;
        detect_count = 1;
        detect_miss_count = 0;
        return false;
      case TrackerFsm::Detecting:
        if (found) {
          detect_count++;
          detect_miss_count = 0;
          if (detect_count >= min_detect) {
            state = TrackerFsm::Tracking;
          }
          return false;
        }
        detect_miss_count++;
        if (detect_miss_count > 1) {
          reset();
          return true;
        }
        return false;
      case TrackerFsm::Tracking:
        if (found) return false;
        temp_lost_count = 1;
        state = TrackerFsm::TempLost;
        return false;
      case TrackerFsm::TempLost:
        if (found) {
          temp_lost_count = 0;
          state = TrackerFsm::Tracking;
          return false;
        }
        temp_lost_count++;
        if (temp_lost_count > max_temp_lost) {
          reset();
          return true;
        }
        return false;
    }
    return false;
  }
};

}  // namespace modules

#endif  // MODULES_ARMOR_TRACKER_FSM_STATE_HPP
