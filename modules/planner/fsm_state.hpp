#ifndef MODULES_PLANNER_FSM_STATE_HPP
#define MODULES_PLANNER_FSM_STATE_HPP

#include <Eigen/Dense>
#include <chrono>
#include <cstdint>
#include <optional>

#include "methods/armor.hpp"
#include "methods/planner/planner.hpp"
#include "methods/tracker/track_state.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

/// 规划模块顶层状态。
enum class PlanState : std::uint8_t
{
  NoGimbal = 0,  ///< 尚未收到云台位姿
  Idle,          ///< 有云台位姿，但无跟踪目标
  Tracking,      ///< 正在跟踪目标（双频：完整 MPC 拍 + 高频插值拍）
};

/// PlannerModule 模块内有限状态机轻量状态（经由 TacT LocalBus `"PlannerState"` 单写多读共享）。
/// 写者：`PlannerSolveProcess`；读者：`PlannerFireProcess`、`PlannerTelemetryProcess`。
struct PlannerFsmState
{
  PlanState state = PlanState::NoGimbal;
  PlanState pre_state = PlanState::NoGimbal;
  std::uint64_t target_epoch = 0;
  bool target_active = false;
  auto_aim::ArmorName target_name = auto_aim::ArmorName::not_armor;
  auto_aim::ArmorType target_type = auto_aim::ArmorType::small;
  int last_update_count = 0;
  std::uint64_t mpc_solve_count = 0;

  void transition(PlanState next) noexcept
  {
    pre_state = state;
    state = next;
  }

  /// 更新目标会话号：目标出现、消失、类别切换或 update_count 回退时递增 epoch。
  void update_target(const std::optional<auto_aim::TrackState> & target)
  {
    if (!target.has_value()) {
      if (target_active) {
        ++target_epoch;
        target_active = false;
      }
      return;
    }

    const int cur_updates = target->track_debug_state().update_count;
    if (
      !target_active || target->name != target_name || target->armor_type != target_type ||
      cur_updates < last_update_count) {
      ++target_epoch;
    }
    target_active = true;
    target_name = target->name;
    target_type = target->armor_type;
    last_update_count = cur_updates;
  }
};

/// 双频 MPC 调度缓存（仅 `PlannerSolveProcess` 私有，不放入 LSM 以避免 500Hz 拷贝大结构体）。
struct MpcScheduleCache
{
  auto_aim::Plan plan{};
  std::uint64_t epoch = 0;
  std::chrono::steady_clock::time_point last_solve_time{};
  bool has_solve_time = false;
  int tick_idx = 0;

  void reset()
  {
    plan = auto_aim::Plan{};
    epoch = 0;
    tick_idx = 0;
    has_solve_time = false;
  }

  bool valid_for(std::uint64_t target_epoch) const
  {
    return plan.control && epoch == target_epoch;
  }

  double dt_since(std::chrono::steady_clock::time_point now, double fallback) const
  {
    return has_solve_time ? tools::delta_time(now, last_solve_time) : fallback;
  }

  bool need_full_solve(
    std::chrono::steady_clock::time_point now, double period_s, std::uint64_t target_epoch) const
  {
    return !valid_for(target_epoch) || tick_idx == 0 || dt_since(now, period_s) >= period_s;
  }

  void mark_solved(std::chrono::steady_clock::time_point now)
  {
    last_solve_time = now;
    has_solve_time = true;
    tick_idx = 0;
  }

  void advance(int divisor) { tick_idx = (tick_idx + 1) % divisor; }
};

/// `PlannerSolveProcess` 单拍输出，供 `PlannerFireProcess` 与 `PlannerTelemetryProcess` 同拍消费。
struct SolveOutput
{
  bool has_plan = false;
  bool is_full_solve = false;
  auto_aim::Plan plan{};
  double fire_thresh = 0.0;
  Eigen::Vector4d debug_xyza{0, 0, 0, 0};
};

}  // namespace modules

#endif  // MODULES_PLANNER_FSM_STATE_HPP
