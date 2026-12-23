#ifndef MODULES_PLANNER_PLAN_PROCESS_HPP
#define MODULES_PLANNER_PLAN_PROCESS_HPP

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>

#include "methods/planner/planner.hpp"
#include "Driver/serial_bus/protocol.hpp"
#include "modules/frame_pipeline.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

template <typename App, typename Policy>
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
  PlanVizFrame viz;
  std::optional<io::GimbalCommand> command;
};

/// 规划过程。挂在 PlannerModule 上。不写串口，命令交给父模块的 OutPort。
template <typename App, typename Policy>
struct PlanProcess : tact::Process<PlannerModule<App, Policy>>
{
  using Base = tact::Process<PlannerModule<App, Policy>>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  SerialSamples samples;
  TableBus::ReadOnly table;
  auto_aim::PlannerParams planner_params;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::Planner> planner;
  std::chrono::steady_clock::time_point t0{};
  uint16_t last_bullet_count = 0;

  /// @param parent 父规划 Module
  explicit PlanProcess(PlannerModule<App, Policy> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    if constexpr (Policy::kChassis) {
      CREATE_GLOBAL_BUS(samples.chassis);
    }
    CREATE_GLOBAL_BUS(table);
    planner_params = assemble_planner(table.value());
    generation = table.value().generation();
    planner = std::make_unique<auto_aim::Planner>(planner_params);
    t0 = std::chrono::steady_clock::now();
  }

  /// 读最新云台状态，规划一拍。空目标或 `!control` 不带命令。
  ///
  /// @param sample 跟踪槽里的目标和本帧装甲板，可为空
  /// @param plan_ts 本拍定时规划节拍时间戳（由 PlannerModule Timer<10> 入口统一生成）
  /// @return 规划调试快照；`command` 有值表示这一拍要下发
  PlanTick apply(
    const TrackFrame & sample,
    std::chrono::steady_clock::time_point plan_ts = std::chrono::steady_clock::now())
  {
    if (table.value().advanced(generation)) {
      planner_params = assemble_planner(table.value());
      planner->apply_params(planner_params);
    }
    PlanTick tick;
    tick.viz.timestamp = plan_ts;
    const auto * current = samples.gimbal.latest();
    if (!current) {
      return tick;
    }
    // 立即值拷贝，缩短对 GlobalBus::latest() 裸指针的引用窗口。
    const auto gs = *current;
    const auto plan = planner->plan(sample.target, gs.bullet_speed);
    const double yaw_err = tools::limit_rad(plan.yaw0 - static_cast<double>(gs.yaw));
    const double pitch_err = plan.pitch0 + static_cast<double>(gs.pitch);
    const bool fire = std::hypot(yaw_err, pitch_err) < planner->fire_thresh();

    tick.viz.control = plan.control;
    tick.viz.fire = fire;
    tick.viz.aim_debug.xyza = planner->debug_xyza;
    tick.viz.aim_debug.valid = plan.control;
    tick.viz.yp_error = Eigen::Vector2d{yaw_err, pitch_err};
    if (sample.target.has_value()) {
      const auto & x = sample.target->ekf_x();
      if (x.size() >= 11) {
        tick.viz.ekf_state = {x[0], x[1], x[3], x[4], x[6], x[7], x[9], x[10]};
        tick.viz.has_ekf = true;
      }
    }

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
    return tick;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_PLAN_PROCESS_HPP
