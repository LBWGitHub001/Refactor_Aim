#ifndef MODULES_PLANNER_PLANNER_MODULE_HPP
#define MODULES_PLANNER_PLANNER_MODULE_HPP

#include <cmath>
#include <memory>

#include <optional>

#ifdef AUTO_AIM_WITH_ALGO
#include "tasks/auto_aim/planner/planner.hpp"
#endif
#include "io/gimbal/gimbal_link.hpp"
#include "modules/topics.hpp"
#include "modules/tact.hpp"
#include "tools/math_tools.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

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

/// 10ms 定时读最新目标。没有新目标也会再规划一拍。
template <typename App>
struct PlannerModule : tact::Module<
                         App,
                         tact::Timer<10>,
                         tact::InPort<TrackFrame, TrackToPlan>,
                         tact::OutPort<AimDebug, PlanToDraw>>
{
  using Base = tact::Module<
    App,
    tact::Timer<10>,
    tact::InPort<TrackFrame, TrackToPlan>,
    tact::OutPort<AimDebug, PlanToDraw>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::PlannerParams, PlannerParamsTopic>;
  using StateBus = tact::GlobalBus<io::GimbalState, GimbalStateLatest>;

  ParamsBus::ReadOnly params_;
  StateBus::ReadOnly gimbal_state_;
  io::GimbalLink & gimbal;

  /// @param parent 装配根
  /// @param link 云台下发接口，禁止通过 parent() 找兄弟模块
  explicit PlannerModule(App & parent, io::GimbalLink & link) : Base(parent), gimbal(link) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    CREATE_GLOBAL_BUS(gimbal_state_);
#ifdef AUTO_AIM_WITH_ALGO
    planner_ = std::make_unique<auto_aim::Planner>(params_.value());
#endif
  }

  void run() override
  {
    const TrackFrame * in = this->Port::template get<TrackToPlan>();
    const io::GimbalState * gs = gimbal_state_.latest();
    io::GimbalState state{};
    if (gs != nullptr) {
      state = *gs;
    }

#ifdef AUTO_AIM_WITH_ALGO
    if (planner_ == nullptr) {
      return;
    }
    std::optional<auto_aim::Target> target;
    if (in != nullptr) {
      target = in->target;
    }
    auto_aim::Plan plan = planner_->plan(target, static_cast<double>(state.bullet_speed));
    AimDebug debug;
    debug.xyza = planner_->debug_xyza;
    debug.valid = plan.control;
    this->Port::template send<PlanToDraw>(std::move(debug));

    if (!plan.control) {
      return;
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
    gimbal.send(cmd);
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
    (void)in;
    (void)state;
#endif
  }

 private:
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Planner> planner_;
#endif
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLANNER_MODULE_HPP
