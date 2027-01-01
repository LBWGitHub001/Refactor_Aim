#ifndef MODULES_PLANNER_SOLVE_PROCESS_HPP
#define MODULES_PLANNER_SOLVE_PROCESS_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/planner/planner.hpp"
#include "modules/params/assemble.hpp"
#include "modules/planner/fsm_state.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// MPC 求解过程：唯一写者维护 LSM `"PlannerState"`，独占 `auto_aim::Planner` 与双频轨迹缓存。
template <typename Parent>
struct PlannerSolveProcess : tact::Process<Parent>
{
  using Base = tact::Process<Parent>;

  tact::LocalRW<PlannerFsmState, "PlannerState"> fsm_state;
  tact::ParamReader params;
  auto_aim::PlannerParams planner_params;
  std::uint64_t generation = ~std::uint64_t{0};
  std::unique_ptr<auto_aim::Planner> planner;

  // 固定 500Hz 发送 + 可配置 MPC 求解频率（mpc_solve_hz）
  static constexpr double kControlSendHz = 500.0;
  int mpc_divisor = 5;
  double mpc_period_s = 0.01;
  MpcScheduleCache cache;

  explicit PlannerSolveProcess(Parent & parent) : Base(parent) {}

  void update_schedule_params()
  {
    const double mpc_hz = std::clamp(planner_params.mpc_solve_hz, 10.0, kControlSendHz);
    planner_params.mpc_solve_hz = mpc_hz;
    mpc_divisor = std::max(1, static_cast<int>(std::lround(kControlSendHz / mpc_hz)));
    mpc_period_s = 1.0 / mpc_hz;
    if (cache.tick_idx >= mpc_divisor) {
      cache.tick_idx = 0;
    }
  }

  void init() override
  {
    this->InitBus(fsm_state);
    this->initParam(params);
    planner_params = assemble_planner(params.value());
    generation = params.value().generation();
    update_schedule_params();
    planner = std::make_unique<auto_aim::Planner>(planner_params);
    cache.reset();
    fsm_state.put(PlannerFsmState{});
  }

  void reset_cache()
  {
    cache.reset();
    if (planner) planner->reset_k_skip();
  }

  SolveOutput apply(
    const TrackFrame & sample, const std::optional<io::GimbalState> & gimbal,
    std::chrono::steady_clock::time_point now)
  {
    // 1. 热调参同步
    if (params.value().advanced(generation)) {
      planner_params = assemble_planner(params.value());
      update_schedule_params();
      planner->apply_params(planner_params);
    }

    // 2. 更新 LSM 顶层状态（NoGimbal / Idle / Tracking）
    auto fsm = fsm_state.get_or(PlannerFsmState{});
    const PlanState next_state =
      !gimbal.has_value() ? PlanState::NoGimbal
                          : (sample.target.has_value() ? PlanState::Tracking : PlanState::Idle);
    fsm.transition(next_state);

    SolveOutput out;
    if (next_state == PlanState::NoGimbal) {
      fsm_state.put(fsm);
      return out;
    }
    if (next_state == PlanState::Idle) {
      fsm.update_target(std::nullopt);
      reset_cache();
      fsm_state.put(fsm);
      return out;
    }

    const auto & gs = *gimbal;
    fsm.update_target(sample.target);
    if (cache.plan.control && cache.epoch != fsm.target_epoch) {
      reset_cache();
    }

    // 3. Tracking 态双频调度：完整 MPC 拍 vs 高频插值拍
    const double dt_since_mpc = cache.dt_since(now, mpc_period_s);
    if (cache.need_full_solve(now, mpc_period_s, fsm.target_epoch)) {
      cache.mark_solved(now);
      ++fsm.mpc_solve_count;

      out.is_full_solve = true;
      out.plan = planner->plan_now(*sample.target, gs.bullet_speed);
      out.has_plan = true;
      out.fire_thresh = planner->fire_thresh(out.plan.dist);
      out.debug_xyza = planner->debug_xyza;

      if (out.plan.control) {
        cache.plan = out.plan;
        cache.epoch = fsm.target_epoch;
      } else {
        cache.plan = auto_aim::Plan{};
        cache.epoch = 0;
      }
    } else if (cache.valid_for(fsm.target_epoch)) {
      if (const auto aim = planner->plan_aim_now(*sample.target, gs.bullet_speed);
          aim.has_value()) {
        auto_aim::Plan live = auto_aim::Planner::interpolate_plan(cache.plan, dt_since_mpc);
        live.target_yaw = static_cast<float>(aim->yaw0);
        live.target_pitch = static_cast<float>(aim->pitch0);
        live.dist = aim->dist;
        live.yaw0 = aim->yaw0;
        live.pitch0 = aim->pitch0;

        out.has_plan = true;
        out.is_full_solve = false;
        out.plan = live;
        out.fire_thresh = planner->fire_thresh(live.dist);
      }
    }

    cache.advance(mpc_divisor);
    fsm_state.put(fsm);
    return out;
  }
};

}  // namespace modules

#endif  // MODULES_PLANNER_SOLVE_PROCESS_HPP
