#ifndef MODULES_PLANNER_PLAN_PROCESS_HPP
#define MODULES_PLANNER_PLAN_PROCESS_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/planner/planner.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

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

/// 一拍规划结果。`command` 有值才让父 Module 往 UART 端口送，`viz` 有值才写 `PlanViz` GSM。
struct PlanTick
{
  std::optional<PlanVizFrame> viz;
  std::optional<io::GimbalCommand> command;
};

/// 规划过程。挂在规划 Module 上。不写串口，命令交给父模块的 OutPort。
template <typename Parent>
struct PlanProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

  SerialSamples samples;
  tact::ParamReader params;
  auto_aim::PlannerParams planner_params;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::Planner> planner;
  std::chrono::steady_clock::time_point t0{};
  bool published_active_viz = false;

  // 固定 500Hz 发送 + 可配置 MPC 求解频率（mpc_solve_hz）与目标 epoch 状态
  static constexpr double kControlSendHz = 500.0;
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
  std::uint16_t last_bullet_count = 0;
  bool has_last_bullet_count = false;
  bool ballistics_marker_active = false;
  std::chrono::steady_clock::time_point last_idle_plot_time{};
  bool has_idle_plot_time = false;

  explicit PlanProcess(Parent & parent) : Base(parent) {}

  void update_schedule_params()
  {
    const double mpc_hz = std::clamp(planner_params.mpc_solve_hz, 10.0, kControlSendHz);
    planner_params.mpc_solve_hz = mpc_hz;
    mpc_divisor = std::max(1, static_cast<int>(std::lround(kControlSendHz / mpc_hz)));
    mpc_period_s = 1.0 / mpc_hz;
    if (tick_idx >= mpc_divisor) {
      tick_idx = 0;
    }
  }

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->initParam(params);
    planner_params = assemble_planner(params.value());
    generation = params.value().generation();
    update_schedule_params();
    planner = std::make_unique<auto_aim::Planner>(planner_params);
    t0 = std::chrono::steady_clock::now();
    published_active_viz = false;
    last_bullet_count = 0;
    has_last_bullet_count = false;
    ballistics_marker_active = false;
    last_idle_plot_time = {};
    has_idle_plot_time = false;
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

  /// 规划单拍入口（由上层 500Hz 定时器驱动）。
  /// 在 `mpc_solve_hz` 节拍执行完整 k-skip MPC、更新缓存与 OmniScope 遥测；
  /// 其余高频拍沿上次 MPC 轨迹插值并轻量刷新锁定板瞄准角与开火门控。
  PlanTick apply(
    const TrackFrame & sample,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
  {
    // 1. 热调参同步：参数表 generation 递增时刷新调度分频与规划器标量参数
    if (params.value().advanced(generation)) {
      planner_params = assemble_planner(params.value());
      update_schedule_params();
      planner->apply_params(planner_params);
    }

    // 2. 读取最新云台位姿；尚未收到下位机数据时清空已有可视化快照并直接返回
    PlanTick tick;
    const auto * current = samples.gimbal.latest();
    if (!current) {
      if (published_active_viz) {
        PlanVizFrame clear;
        clear.timestamp = now;
        clear.has_sample = false;
        clear.control = false;
        tick.viz = std::move(clear);
        published_active_viz = false;
      }
      return tick;
    }
    const auto gs = *current;

    // 3. 目标丢失/空闲分支：清空 3D 弹道 Marker，按 mpc_period_s 节流上报云台基础遥测与离线快照
    update_epoch(sample.target);
    if (!sample.target.has_value()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      if (ballistics_marker_active) {
        omniscope::plot_markers(tools::viz::ballistics_markers_clear());
        ballistics_marker_active = false;
      }
      const double dt_idle =
        has_idle_plot_time ? tools::delta_time(now, last_idle_plot_time) : mpc_period_s;
      if (dt_idle >= mpc_period_s) {
        last_idle_plot_time = now;
        has_idle_plot_time = true;
        const bool fired = has_last_bullet_count && (gs.bullet_count > last_bullet_count);
        last_bullet_count = gs.bullet_count;
        has_last_bullet_count = true;
        nlohmann::json plot_data;
        plot_data["gimbal_yaw"] = gs.yaw;
        plot_data["gimbal_pitch"] = gs.pitch;
        plot_data["fire"] = 0;
        omniscope::plot(plot_data);

        nlohmann::json cache_data;
        cache_data["t"] = tools::delta_time(now, t0);
        cache_data["gimbal_yaw"] = gs.yaw;
        cache_data["gimbal_pitch"] = gs.pitch;
        cache_data["gimbal_yaw_vel"] = gs.yaw_vel;
        cache_data["gimbal_pitch_vel"] = gs.pitch_vel;
        cache_data["gimbal_qw"] = gs.q.w();
        cache_data["gimbal_qx"] = gs.q.x();
        cache_data["gimbal_qy"] = gs.q.y();
        cache_data["gimbal_qz"] = gs.q.z();
        cache_data["bullet_speed"] = gs.bullet_speed;
        cache_data["bullet_count"] = gs.bullet_count;
        cache_data["gimbal_mode"] = static_cast<int>(gs.mode);
        cache_data["fired"] = fired ? 1 : 0;
        omniscope::cache(cache_data);
      }
#endif
      if (published_active_viz) {
        PlanVizFrame clear;
        clear.timestamp = now;
        clear.has_sample = false;
        clear.control = false;
        tick.viz = std::move(clear);
        published_active_viz = false;
      }
      return tick;
    }

    // 4. 双频调度判定：目标切换时清空旧缓存并强制触发完整 MPC；否则按 tick_idx / 经过时间决定是否重解
    if (cached_plan.control && target_epoch != cached_epoch) {
      reset_cache();
    }

    const double dt_since_mpc =
      has_mpc_time ? tools::delta_time(now, last_mpc_time) : mpc_period_s;
    const bool run_full_mpc =
      !cached_plan.control || tick_idx == 0 || dt_since_mpc >= mpc_period_s;

    if (run_full_mpc) {
      // 4a. 完整 MPC 拍：执行 plan_now -> 开火门控 -> 组装 GimbalCommand -> 上报 plot/cache/3D 弹道 -> 更新 PlanViz
      last_mpc_time = now;
      has_mpc_time = true;
      tick_idx = 0;
      const auto plan = planner->plan_now(*sample.target, gs.bullet_speed);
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

      const double yaw_err =
        tools::limit_rad(static_cast<double>(plan.target_yaw) - static_cast<double>(gs.yaw));
      const double pitch_err =
        static_cast<double>(plan.target_pitch) - static_cast<double>(gs.pitch);

#ifdef AUTO_AIM_WITH_OMNISCOPE
      const bool fired = has_last_bullet_count && (gs.bullet_count > last_bullet_count);
      last_bullet_count = gs.bullet_count;
      has_last_bullet_count = true;

      nlohmann::json plot_data;
      plot_data["gimbal_yaw"] = gs.yaw;
      plot_data["gimbal_pitch"] = gs.pitch;
      plot_data["plan_yaw"] = plan.yaw;
      plot_data["plan_pitch"] = plan.pitch;
      plot_data["plan_yaw_vel"] = plan.yaw_vel;
      plot_data["plan_pitch_vel"] = plan.pitch_vel;
      plot_data["plan_yaw_acc"] = plan.yaw_acc;
      plot_data["plan_pitch_acc"] = plan.pitch_acc;
      plot_data["plan_yaw0"] = plan.yaw0;
      plot_data["plan_pitch0"] = plan.pitch0;
      plot_data["plan_dist"] = plan.dist;
      plot_data["fire"] = fire ? 1 : 0;
      plot_data["yp_error"] = std::hypot(yaw_err, pitch_err);
      plot_data["fire_thresh"] = f_thresh;
      omniscope::plot(plot_data);

      nlohmann::json cache_data;
      cache_data["t"] = tools::delta_time(now, t0);
      cache_data["gimbal_yaw"] = gs.yaw;
      cache_data["gimbal_pitch"] = gs.pitch;
      cache_data["gimbal_yaw_vel"] = gs.yaw_vel;
      cache_data["gimbal_pitch_vel"] = gs.pitch_vel;
      cache_data["gimbal_qw"] = gs.q.w();
      cache_data["gimbal_qx"] = gs.q.x();
      cache_data["gimbal_qy"] = gs.q.y();
      cache_data["gimbal_qz"] = gs.q.z();
      cache_data["bullet_speed"] = gs.bullet_speed;
      cache_data["bullet_count"] = gs.bullet_count;
      cache_data["gimbal_mode"] = static_cast<int>(gs.mode);
      cache_data["plan_target_yaw"] = plan.target_yaw;
      cache_data["plan_target_pitch"] = plan.target_pitch;
      cache_data["plan_target_age"] = plan.target_age;
      cache_data["plan_delay_time"] = plan.delay_time;
      cache_data["plan_fly_time"] = plan.fly_time;
      cache_data["plan_hit_dt"] = plan.hit_dt;
      cache_data["fired"] = fired ? 1 : 0;
      cache_data["k_skip"] = plan.k_skip;
      cache_data["is_lock"] = plan.is_lock ? 1 : 0;
      cache_data["fire_mpc"] = plan.fire_mpc ? 1 : 0;
      cache_data["yp_error_yaw"] = yaw_err;
      cache_data["yp_error_pitch"] = pitch_err;
      omniscope::cache(cache_data);

      // 三维弹道曲线与预测命中点 Marker（plan.pitch 抬头为正）
      if (plan.control && plan.dist > 0.1) {
        omniscope::plot_markers(tools::viz::ballistics_markers(
          plan.yaw, plan.pitch, gs.bullet_speed, plan.dist, &planner->debug_xyza));
        ballistics_marker_active = true;
      } else if (ballistics_marker_active) {
        omniscope::plot_markers(tools::viz::ballistics_markers_clear());
        ballistics_marker_active = false;
      }
#else
      (void)yaw_err;
      (void)pitch_err;
#endif

      PlanVizFrame viz;
      viz.timestamp = now;
      viz.has_sample = true;
      viz.control = plan.control;
      viz.aim_debug.xyza = planner->debug_xyza;
      viz.aim_debug.valid = plan.control;
      tick.viz = std::move(viz);
      published_active_viz = plan.control;
    } else if (cached_plan.control && target_epoch == cached_epoch) {
      // 4b. 高频插值拍：沿上次完整 MPC 的未来轨迹插值，并轻量刷新锁定板 (yaw0, pitch0, dist) 与实时开火门控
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

    // 5. 推进 500Hz -> mpc_solve_hz 的分频计数器
    tick_idx = (tick_idx + 1) % mpc_divisor;
    return tick;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLAN_PROCESS_HPP
