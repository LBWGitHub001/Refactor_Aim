#pragma once

#include <optional>
#include <omniscope/omniscope.hpp>
#include "methods/tracker/kalman_markers.hpp"
#include "tools/math_tools.hpp"

#include "methods/planner/planner.hpp"
#include "methods/tracker/tracker.hpp"
#include "modules/frame_pipeline.hpp"
#include "modules/detector/frame.hpp"
#include "tools/img_tools.hpp"

#include "modules/mpc_sample.hpp"

namespace modules
{
/// 共享规划、命令发送与诊断。策略只负责设备特有的状态和观测。
template <typename Parent, typename Policy>
struct MpcPlanProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;
  tact::GlobalBus<auto_aim::PlannerParams, PlannerParamsTopic>::ReadOnly params;
  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    if constexpr (Policy::kChassis) {
      CREATE_GLOBAL_BUS(samples.chassis);
    }
    CREATE_GLOBAL_BUS(params);
    planner = std::make_unique<auto_aim::Planner>(params.value());
    t0 = std::chrono::steady_clock::now();
  }
  std::unique_ptr<auto_aim::Planner> planner;
  std::chrono::steady_clock::time_point t0{};
  uint16_t last_bullet_count = 0;

  void apply(const modules::TrackingSample & sample)
  {
    const auto * current = samples.gimbal.latest();
    if (!current) return;
    const auto & target = sample.target;
    const auto gs = *current;
    auto plan = planner->plan(target, gs.bullet_speed);
    const auto yaw_err = tools::limit_rad(plan.yaw0 - gs.yaw);
    const auto pitch_err = plan.pitch0 + gs.pitch;
    const auto yp_error = std::hypot(yaw_err, pitch_err);
    const bool fire = yp_error < planner->fire_thresh();
    if (plan.control) {
      this->parent().send_command(io::GimbalCommand{
        plan.control, fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
        plan.pitch_acc});
    }
    auto fired = gs.bullet_count > last_bullet_count;
    last_bullet_count = gs.bullet_count;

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
    data["111111111111111"] = yp_error;

    data["fire"] = fire ? 1 : 0;
    data["fired"] = fired ? 1 : 0;

    if (target.has_value()) {
      data["target_x"] = target->ekf_x()[0];
      data["target_vx"] = target->ekf_x()[1];
      data["target_y"] = target->ekf_x()[3];
      data["target_vy"] = target->ekf_x()[4];
      data["target_z"] = target->ekf_x()[6];
      data["target_vz"] = target->ekf_x()[7];
      data["target_yaw"] = target->ekf_x()[9];
      data["target_yaw_vel"] = target->ekf_x()[10];
    }
    Policy::append_debug(samples, sample, data);
    if (target.has_value()) {
      data["w"] = target->ekf_x()[10];
      omniscope::plot_markers(tools::viz::kalman_markers(*target));
    } else {
      data["w"] = 0.0;
    }
    omniscope::plot(data);
  }
};
}  // namespace modules
