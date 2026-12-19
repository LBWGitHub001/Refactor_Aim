#ifndef MODULES_AUTO_AIM_GIMBAL_MPC_HPP
#define MODULES_AUTO_AIM_GIMBAL_MPC_HPP

#include "Driver/serial_bus/protocol.hpp"
#include "modules/frame_pipeline.hpp"
#include "methods/tracker/tracker.hpp"
#include "methods/planner/planner.hpp"
#include "tools/math_tools.hpp"
#include <omniscope/omniscope.hpp>

namespace modules::gimbal_mpc
{

/// 适配设备的姿态采样与观测调试。
struct TrackingPolicy
{
  static constexpr bool kChassis = false;

  static auto track(
    const SerialSamples &, auto_aim::Tracker & tracker, std::list<auto_aim::Armor> & armors,
    std::chrono::steady_clock::time_point t)
  {
    return tracker.track(armors, t);
  }

  static void append_debug(
    const SerialSamples &, const TrackingSample & sample, nlohmann::json & data)
  {
    const auto & target = sample.target;
    const auto & armors = sample.armors;
    if (target.has_value() && !armors.empty()) {
      for (const auto & a : armors) {
        if (a.name == target->name && a.type == target->armor_type) {
          data["obs_yaw"] = a.ypd_in_world[0];        // z[0]
          data["obs_pitch"] = a.ypd_in_world[1];      // z[1]
          data["obs_dist"] = a.ypd_in_world[2];       // z[2]
          data["obs_armor_yaw"] = a.ypr_in_world[0];  // z[3]
          break;
        }
      }
    }
    if (!armors.empty()) {
      auto armor = armors.front();
      data["measure_yaw"] = armor.yaw_raw;
    }
  }
};

}  // namespace modules::gimbal_mpc

#endif  // MODULES_AUTO_AIM_GIMBAL_MPC_HPP
