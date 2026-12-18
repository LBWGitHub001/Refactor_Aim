#ifndef MODULES_AUTO_AIM_GIMBAL_MPC_HPP
#define MODULES_AUTO_AIM_GIMBAL_MPC_HPP

#include "modules/hardware/gimbal/gimbal.hpp"
#include "modules/auto_aim/mpc_modules.hpp"

namespace modules::gimbal_mpc
{

/// 适配设备的姿态采样与观测调试。
struct TrackingPolicy
{
  using Driver = io::Gimbal;
  Driver * driver = nullptr;

  auto track(
    auto_aim::Solver & solver, auto_aim::Tracker & tracker, std::list<auto_aim::Armor> & armors,
    std::chrono::steady_clock::time_point t)
  {
    auto & gimbal = *driver;
    solver.set_R_gimbal2world(gimbal.q(t));
    return tracker.track(armors, t);
  }

  static auto state(Driver & device) { return device.state(); }

  static void append_debug(Driver &, const TrackingSample & sample, nlohmann::json & data)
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
