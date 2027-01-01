#ifndef MODULES_PLANNER_FIRE_PROCESS_HPP
#define MODULES_PLANNER_FIRE_PROCESS_HPP

#include <cmath>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/planner/planner.hpp"
#include "modules/planner/fsm_state.hpp"
#include "modules/tact.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

/// 统一开火门控：要求 control && is_lock（防止 SLEW 回拉期误开火），
/// 并以 target_yaw / target_pitch（抬头为负）与 gs.yaw / gs.pitch（抬头为负）做独立矩形判定，
/// 避免 pitch 轻微静差挤压 yaw 容差。
inline bool command_fire(
  const auto_aim::Plan & plan, const io::GimbalState & gs, double fire_thresh)
{
  if (!plan.control || !plan.is_lock) return false;
  const double yaw_err =
    tools::limit_rad(static_cast<double>(plan.target_yaw) - static_cast<double>(gs.yaw));
  const double pitch_err = static_cast<double>(plan.target_pitch) - static_cast<double>(gs.pitch);
  return std::abs(yaw_err) <= fire_thresh && std::abs(pitch_err) <= fire_thresh * 1.5;
}

/// 开火门控过程单拍输出。
struct FireOutput
{
  bool fire = false;
  std::optional<io::GimbalCommand> command;
};

/// 开火门控与云台指令组装过程：只读 LSM `"PlannerState"`。
template <typename Parent>
struct PlannerFireProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

  tact::LocalRead<PlannerFsmState, "PlannerState"> fsm_state;

  explicit PlannerFireProcess(Parent & parent) : Base(parent) {}

  void init() override { this->InitBus(fsm_state); }

  static io::GimbalCommand make_command(const auto_aim::Plan & plan, bool fire)
  {
    io::GimbalCommand cmd;
    cmd.control = plan.control;
    cmd.fire = fire;
    cmd.yaw = plan.yaw;
    cmd.yaw_vel = plan.yaw_vel;
    cmd.yaw_acc = plan.yaw_acc;
    cmd.pitch = plan.pitch;
    cmd.pitch_vel = plan.pitch_vel;
    cmd.pitch_acc = plan.pitch_acc;
    cmd.distance = static_cast<float>(plan.dist);
    cmd.yaw0 = static_cast<float>(plan.yaw0);
    return cmd;
  }

  FireOutput apply(const SolveOutput & solved, const io::GimbalState & gs) const
  {
    FireOutput out;
    const auto fsm = fsm_state.get_or(PlannerFsmState{});
    if (fsm.state != PlanState::Tracking || !solved.has_plan) {
      return out;
    }

    out.fire = command_fire(solved.plan, gs, solved.fire_thresh);
    if (solved.plan.control) {
      out.command = make_command(solved.plan, out.fire);
    }
    return out;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_FIRE_PROCESS_HPP
