#ifndef MODULES_AUTO_AIM_CHASSIS_MPC_HPP
#define MODULES_AUTO_AIM_CHASSIS_MPC_HPP

#include "serial_bus.hpp"
#include "modules/auto_aim/mpc_modules.hpp"

namespace modules::chassis_mpc
{

/// 适配设备的姿态采样与观测调试。
struct TrackingPolicy
{
  using Driver = io::SerialBus;
  Driver * driver = nullptr;

  auto track(
    auto_aim::Solver & solver, auto_aim::Tracker & tracker, std::list<auto_aim::Armor> & armors,
    std::chrono::steady_clock::time_point t)
  {
    auto & bus = *driver;
    const auto gs = bus.getGimbalState(t);
    auto rs = bus.getReferenceState();
    auto cs = bus.getChassisState(t);
    solver.set_R_gimbal2world(gs.q);
    auto targets = tracker.track(armors, t, rs, cs);
    const auto acc = tracker.ego_acc();
    nlohmann::json motion;
    motion["ego_acc_valid"] = acc ? 1 : 0;
    motion["ego_acc_world_x"] = acc ? acc->x() : 0.0;
    motion["ego_acc_world_y"] = acc ? acc->y() : 0.0;
    if (!targets.empty()) {
      for (const auto & a : armors) {
        if (a.name == targets.front().name && a.type == targets.front().armor_type) {
          motion["obs_yaw"] = a.ypd_in_world[0];        // z[0]
          motion["obs_pitch"] = a.ypd_in_world[1];      // z[1]
          motion["obs_dist"] = a.ypd_in_world[2];       // z[2]
          motion["obs_armor_yaw"] = a.ypr_in_world[0];  // z[3]
          break;
        }
      }
    }
    if (!armors.empty()) motion["measure_yaw"] = armors.front().yaw_raw;
    omniscope::plot(motion);
    return targets;
  }

  static auto state(Driver & device) { return device.getGimbalState(); }

  static void append_debug(Driver & device, const TrackingSample &, nlohmann::json & data)
  {
    const auto cs = device.getChassisState();
    data["acc_x"] = cs.acc_x;
    data["acc_y"] = cs.acc_y;
    data["acc_z"] = cs.acc_z;
  }
};

}  // namespace modules::chassis_mpc

#endif  // MODULES_AUTO_AIM_CHASSIS_MPC_HPP
