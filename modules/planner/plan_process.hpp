#ifndef MODULES_PLANNER_PLAN_PROCESS_HPP
#define MODULES_PLANNER_PLAN_PROCESS_HPP

#include <cmath>
#include <memory>
#include <optional>

#ifdef AUTO_AIM_WITH_ALGO
#include "modules/planner/planner.hpp"
#endif
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>
#endif
#include "modules/gimbal_link.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

template <typename App>
struct PlannerModule;

#ifdef AUTO_AIM_WITH_ALGO
/// 源程序用 hypot(yaw0-gs.yaw, pitch0+gs.pitch) 和 fire_thresh 比，不用 Plan::fire。
///
/// @param plan `Planner::plan` 的输出，用其中的 yaw0/pitch0
/// @param gs 这一拍云台角，单位弧度
/// @param fire_thresh 开火角误差阈值，单位弧度
/// @return 瞄准误差小于阈值则为真
inline bool command_fire(
  const auto_aim::Plan & plan, const io::GimbalState & gs, double fire_thresh)
{
  const double yaw_err = tools::limit_rad(plan.yaw0 - static_cast<double>(gs.yaw));
  const double pitch_err = plan.pitch0 + static_cast<double>(gs.pitch);
  return std::hypot(yaw_err, pitch_err) < fire_thresh;
}
#endif

/// 一拍规划结果。`command` 有值才让父 Module 往 UART 端口送。
struct PlanTick
{
  AimDebug debug;
  std::optional<io::GimbalCommand> command;
};

/// 规划过程。挂在 PlannerModule 上。不写串口，命令交给父模块的 OutPort。
template <typename App>
struct PlanProcess : tact::Process<PlannerModule<App>>
{
  using Base = tact::Process<PlannerModule<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::PlannerParams, PlannerParamsTopic>;
  using StateBus = tact::GlobalBus<io::GimbalState, GimbalStateTopic>;

  ParamsBus::ReadOnly params_;
  StateBus::ReadOnly gimbal_state_;

  /// @param parent 父规划 Module
  explicit PlanProcess(PlannerModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    gimbal_state_ = this->parent().parent().gimbal_states;
#ifdef AUTO_AIM_WITH_ALGO
    planner_ = std::make_unique<auto_aim::Planner>(params_.value());
#endif
  }

  /// 读最新云台状态，规划一拍。空目标或 `!control` 不带命令。
  ///
  /// @param target 跟踪槽里的目标，可为空
  /// @return 画点用的瞄准点；`command` 有值表示这一拍要下发
  PlanTick apply(const std::optional<auto_aim::Target> & target)
  {
    PlanTick tick;
#ifdef AUTO_AIM_WITH_ALGO
    if (planner_ == nullptr) {
      return tick;
    }
    const io::GimbalState * gs = gimbal_state_.latest();
    io::GimbalState state{};
    if (gs != nullptr) {
      state = *gs;
    }
    const auto_aim::Plan plan = planner_->plan(target, static_cast<double>(state.bullet_speed));
    tick.debug.xyza = planner_->debug_xyza;
    tick.debug.valid = plan.control;
    if (!plan.control) {
      return tick;
    }
    const bool fire = command_fire(plan, state, planner_->fire_thresh());
    io::GimbalCommand cmd;
    cmd.control = plan.control;
    cmd.fire = fire;
    cmd.yaw = plan.yaw;
    cmd.yaw_vel = plan.yaw_vel;
    cmd.yaw_acc = plan.yaw_acc;
    cmd.pitch = plan.pitch;
    cmd.pitch_vel = plan.pitch_vel;
    cmd.pitch_acc = plan.pitch_acc;
    tick.command = cmd;
#ifdef AUTO_AIM_WITH_OMNISCOPE
    nlohmann::json data;
    data["plan_yaw"] = plan.yaw;
    data["plan_pitch"] = plan.pitch;
    data["plan_yaw0"] = plan.yaw0;
    data["plan_pitch0"] = plan.pitch0;
    data["fire"] = fire ? 1 : 0;
    omniscope::plot(data);
#endif
#else
    (void)target;
#endif
    return tick;
  }

 private:
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Planner> planner_;
#endif
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLAN_PROCESS_HPP
