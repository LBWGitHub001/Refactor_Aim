#ifndef MODULES_PLANNER_PLAN_PROCESS_HPP
#define MODULES_PLANNER_PLAN_PROCESS_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/planner/planner.hpp"
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

struct PlannerModule;

/// 统一开火门控：要求 control && fire（含 k-skip is_lock && fire_mpc），
/// 并以 target_yaw / target_pitch（向上为负）与 gs.yaw / gs.pitch（向上为正）对比。
inline bool command_fire(
  const auto_aim::Plan & plan, const io::GimbalState & gs, double fire_thresh)
{
  if (!plan.control || !plan.fire) return false;
  const double yaw_err =
    tools::limit_rad(static_cast<double>(plan.target_yaw) - static_cast<double>(gs.yaw));
  const double pitch_err = static_cast<double>(plan.target_pitch) + static_cast<double>(gs.pitch);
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

  // 可配置双频调度（control_send_hz / mpc_solve_hz）与目标 epoch 状态
  int mpc_divisor = 5;
  double mpc_period_s = 0.01;
  std::chrono::steady_clock::time_point last_mpc_time{};
  bool has_mpc_time = false;
  int tick_idx = 0;
  std::uint64_t target_epoch = 0;
  std::uint64_t cached_epoch = 0;
  bool had_target = false;
  auto_aim::ArmorName last_target_name = auto_aim::ArmorName::not_armor;
  auto_aim::ArmorType last_target_type = auto_aim::ArmorType::small;
  int last_update_count = 0;
  auto_aim::Plan cached_plan{};

  explicit PlanProcess(PlannerModule & parent) : Base(parent) {}

  void update_schedule_params()
  {
    const double send_hz = std::clamp(planner_params.control_send_hz, 10.0, 2000.0);
    const double mpc_hz = std::clamp(planner_params.mpc_solve_hz, 10.0, send_hz);
    planner_params.control_send_hz = send_hz;
    planner_params.mpc_solve_hz = mpc_hz;
    mpc_divisor = std::max(1, static_cast<int>(std::lround(send_hz / mpc_hz)));
    mpc_period_s = 1.0 / mpc_hz;
    if (tick_idx >= mpc_divisor) {
      tick_idx = 0;
    }
  }

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(samples.chassis);
    this->initParam(params);
    planner_params = assemble_planner(params.value());
    generation = params.value().generation();
    update_schedule_params();
    planner = std::make_unique<auto_aim::Planner>(planner_params);
    t0 = std::chrono::steady_clock::now();
    reset_cache();
  }

  void reset_cache()
  {
    cached_plan = auto_aim::Plan{};
    cached_epoch = 0;
    tick_idx = 0;
    has_mpc_time = false;
    if (planner) planner->reset_k_skip();
  }

  void update_epoch(const std::optional<auto_aim::TrackState> & target)
  {
    if (!target.has_value()) {
      if (had_target) {
        ++target_epoch;
        had_target = false;
      }
      reset_cache();
      return;
    }

    const int update_count = target->track_debug_state().update_count;
    if (
      !had_target || target->name != last_target_name || target->armor_type != last_target_type ||
      update_count < last_update_count) {
      ++target_epoch;
    }
    had_target = true;
    last_target_name = target->name;
    last_target_type = target->armor_type;
    last_update_count = update_count;
  }

  PlanTick apply(const TrackFrame & sample)
  {
    if (params.value().advanced(generation)) {
      planner_params = assemble_planner(params.value());
      update_schedule_params();
      planner->apply_params(planner_params);
    }

    PlanTick tick;
    const auto * current = samples.gimbal.latest();
    if (!current) {
      return tick;
    }
    const auto gs = *current;

    update_epoch(sample.target);
    if (!sample.target.has_value()) {
      return tick;
    }

    // 目标切换：立即重置 k-skip 与旧缓存，本拍强制执行完整 MPC
    if (cached_plan.control && target_epoch != cached_epoch) {
      reset_cache();
    }

    const auto now = std::chrono::steady_clock::now();
    const double dt_since_mpc =
      has_mpc_time ? tools::delta_time(now, last_mpc_time) : mpc_period_s;
    const bool run_full_mpc =
      !cached_plan.control || tick_idx == 0 || dt_since_mpc >= mpc_period_s;

    if (run_full_mpc) {
      last_mpc_time = now;
      has_mpc_time = true;
      tick_idx = 0;
      const auto plan = planner->plan_now(*sample.target, gs.bullet_speed);
      tick.debug.xyza = planner->debug_xyza;
      tick.debug.valid = plan.control;
      const double f_thresh = planner->fire_thresh(plan.dist);
      const bool fire = command_fire(plan, gs, f_thresh);
      if (plan.control) {
        cached_plan = plan;
        cached_epoch = target_epoch;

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
        tick.command = cmd;
      } else {
        cached_plan = auto_aim::Plan{};
        cached_epoch = 0;
      }

#ifdef AUTO_AIM_WITH_OMNISCOPE
      const double yaw_err =
        tools::limit_rad(static_cast<double>(plan.target_yaw) - static_cast<double>(gs.yaw));
      const double pitch_err =
        static_cast<double>(plan.target_pitch) + static_cast<double>(gs.pitch);
      const double yp_error = std::hypot(yaw_err, pitch_err);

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
      data["plan_target_yaw"] = plan.target_yaw;
      data["k_skip"] = plan.k_skip;
      data["is_lock"] = plan.is_lock ? 1 : 0;
      data["fire_mpc"] = plan.fire_mpc ? 1 : 0;
      data["yp_error"] = yp_error;
      data["fire_thresh"] = f_thresh;
      data["plan_dist"] = plan.dist;
      data["plan_target_age"] = plan.target_age;
      data["plan_delay_time"] = plan.delay_time;
      data["plan_fly_time"] = plan.fly_time;
      data["plan_hit_dt"] = plan.hit_dt;
      data["fire"] = fire ? 1 : 0;
      const bool fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;
      data["fired"] = fired ? 1 : 0;
      const auto x = sample.target->ekf_x();
      if (x.size() >= 15) {
        data["target_x"] = x[0];
        data["target_vx"] = x[1];
        data["target_y"] = x[2];
        data["target_vy"] = x[3];
        data["target_z"] = x[4];
        data["target_vz"] = x[5];
        data["target_yaw"] = x[6];
        data["target_yaw_vel"] = x[7];
        data["w"] = x[7];
        omniscope::plot_markers(tools::viz::kalman_markers(*sample.target));
      } else {
        data["w"] = 0.0;
      }
      if (sample.target->imm_enabled()) {
        const auto diag = sample.target->imm_diagnostics();
        data["mu_cv"] = diag.mu_cv;
        data["mu_ca"] = diag.mu_ca;
      }
      if (const auto * ch = samples.chassis.latest()) {
        data["acc_x"] = ch->acc_x;
        data["acc_y"] = ch->acc_y;
        data["acc_z"] = ch->acc_z;
      } else if (!sample.armors.empty()) {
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
    } else if (cached_plan.control && target_epoch == cached_epoch) {
      // 高频拍：沿上次 MPC 未来轨迹插值，并轻量刷新 locked plate (yaw0, pitch0, dist) 与开火门控
      tick.debug.xyza = planner->debug_xyza;
      tick.debug.valid = true;
      if (const auto aim = planner->plan_aim_now(*sample.target, gs.bullet_speed);
          aim.has_value()) {
        auto_aim::Plan live = auto_aim::Planner::interpolate_plan(cached_plan, dt_since_mpc);
        live.target_yaw = static_cast<float>(aim->yaw0);
        live.target_pitch = static_cast<float>(aim->pitch0);
        live.dist = aim->dist;
        live.yaw0 = aim->yaw0;
        live.pitch0 = aim->pitch0;
        const double f_thresh = planner->fire_thresh(live.dist);
        const bool fire = command_fire(live, gs, f_thresh);
        io::GimbalCommand cmd;
        cmd.control = live.control;
        cmd.fire = fire;
        cmd.yaw = live.yaw;
        cmd.yaw_vel = live.yaw_vel;
        cmd.yaw_acc = live.yaw_acc;
        cmd.pitch = live.pitch;
        cmd.pitch_vel = live.pitch_vel;
        cmd.pitch_acc = live.pitch_acc;
        cmd.distance = static_cast<float>(live.dist);
        cmd.yaw0 = static_cast<float>(live.yaw0);
        tick.command = cmd;
      }
    }

    tick_idx = (tick_idx + 1) % mpc_divisor;
    return tick;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLAN_PROCESS_HPP
