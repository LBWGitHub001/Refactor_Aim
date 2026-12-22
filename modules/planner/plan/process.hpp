#ifndef MODULES_PLANNER_PLAN_PROCESS_HPP
#define MODULES_PLANNER_PLAN_PROCESS_HPP

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>

#include "methods/planner/planner.hpp"
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif
#include "Driver/serial_bus/protocol.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

struct PlannerModule;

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

/// 一拍规划结果。`command` 有值才让父 Module 往 UART 端口送。
struct PlanTick
{
  AimDebug debug;
  std::optional<io::GimbalCommand> command;
};

/// 规划过程。挂在 PlannerModule 上。不写串口，命令交给父模块的 OutPort。
struct PlanProcess : tact::Process<PlannerModule>
{
  using Base = tact::Process<PlannerModule>;

  SerialSamples samples;
  tact::ParamReader params;
  auto_aim::PlannerParams planner_params;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::Planner> planner;
  std::chrono::steady_clock::time_point t0{};
  uint16_t last_bullet_count = 0;

  /// @param parent 父规划 Module
  explicit PlanProcess(PlannerModule & parent) : Base(parent) {}

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(samples.chassis);
    this->initParam(params);
    planner_params = assemble_planner(params.value());
    generation = params.value().generation();
    planner = std::make_unique<auto_aim::Planner>(planner_params);
    t0 = std::chrono::steady_clock::now();
  }

  /// 读最新云台状态，规划一拍。空目标或 `!control` 不带命令。
  ///
  /// @param sample 跟踪槽里的目标和本帧装甲板，可为空
  /// @return 画点用的瞄准点；`command` 有值表示这一拍要下发
  PlanTick apply(const TrackFrame & sample)
  {
    if (params.value().advanced(generation)) {
      planner_params = assemble_planner(params.value());
      planner->apply_params(planner_params);
    }
    PlanTick tick;
    const auto * current = samples.gimbal.latest();
    if (!current) {
      return tick;
    }
    const auto gs = *current;
    const auto plan = planner->plan(sample.target, gs.bullet_speed);
    tick.debug.xyza = planner->debug_xyza;
    tick.debug.valid = plan.control;
    const bool fire = command_fire(plan, gs, planner->fire_thresh());
    if (plan.control) {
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
    }
#ifdef AUTO_AIM_WITH_OMNISCOPE
    nlohmann::json data;
    data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);
    data["gimbal_yaw"] = gs.yaw;
    data["gimbal_yaw_vel"] = gs.yaw_vel;
    data["gimbal_pitch"] = gs.pitch;
    data["gimbal_pitch_vel"] = gs.pitch_vel;
    data["plan_yaw"] = plan.yaw;
    data["plan_yaw_vel"] = plan.yaw_vel;
    data["plan_yaw_acc"] = plan.yaw_acc;
    data["plan_pitch"] = plan.pitch;
    data["plan_pitch_vel"] = plan.pitch_vel;
    data["plan_pitch_acc"] = plan.pitch_acc;
    data["plan_pitch0"] = plan.pitch0;
    data["plan_yaw0"] = plan.yaw0;
    data["fire"] = fire ? 1 : 0;
    const bool fired = gs.bullet_count > last_bullet_count;
    last_bullet_count = gs.bullet_count;
    data["fired"] = fired ? 1 : 0;
    if (sample.target.has_value()) {
      data["target_x"] = sample.target->ekf_x()[0];
      data["target_vx"] = sample.target->ekf_x()[1];
      data["target_y"] = sample.target->ekf_x()[3];
      data["target_vy"] = sample.target->ekf_x()[4];
      data["target_z"] = sample.target->ekf_x()[6];
      data["target_vz"] = sample.target->ekf_x()[7];
      data["target_yaw"] = sample.target->ekf_x()[9];
      data["target_yaw_vel"] = sample.target->ekf_x()[10];
      data["w"] = sample.target->ekf_x()[10];
      omniscope::plot_markers(tools::viz::kalman_markers(*sample.target));
    } else {
      data["w"] = 0.0;
    }
    if (const auto * current = samples.chassis.latest()) {
      data["acc_x"] = current->acc_x;
      data["acc_y"] = current->acc_y;
      data["acc_z"] = current->acc_z;
    } else if (sample.target.has_value() && !sample.armors.empty()) {
      for (const auto & a : sample.armors) {
        if (a.name == sample.target->name && a.type == sample.target->armor_type) {
          data["obs_yaw"] = a.ypd_in_world[0];
          data["obs_pitch"] = a.ypd_in_world[1];
          data["obs_dist"] = a.ypd_in_world[2];
          data["obs_armor_yaw"] = a.ypr_in_world[0];
          break;
        }
      }
    }
    omniscope::plot(data);
#endif
    return tick;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLAN_PROCESS_HPP
