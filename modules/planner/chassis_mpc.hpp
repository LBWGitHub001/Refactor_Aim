#ifndef MODULES_AUTO_AIM_CHASSIS_MPC_HPP
#define MODULES_AUTO_AIM_CHASSIS_MPC_HPP

#include <nlohmann/json.hpp>
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

#include "methods/tracker/tracker.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/topics.hpp"

namespace modules::chassis_mpc
{

/// 适配设备的姿态采样与观测调试。
struct TrackingPolicy
{
  static constexpr bool kChassis = true;

  static auto track(
    const SerialSamples & samples, auto_aim::Tracker & tracker, std::list<auto_aim::Armor> & armors,
    std::chrono::steady_clock::time_point t)
  {
    io::ReferenceState rs{};
    if (const auto * latest = samples.reference.latest()) rs = *latest;
    std::optional<io::ChassisState> cs;
    if (auto sample = samples.chassis.at(to_ts(t))) cs = *sample->get();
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
#ifdef AUTO_AIM_WITH_OMNISCOPE
    omniscope::plot(motion);
#endif
    return targets;
  }

  static void append_debug(const SerialSamples & samples, const TrackFrame &, nlohmann::json & data)
  {
    const auto * current = samples.chassis.latest();
    if (!current) return;
    const auto cs = *current;
    data["acc_x"] = cs.acc_x;
    data["acc_y"] = cs.acc_y;
    data["acc_z"] = cs.acc_z;
  }
};

}  // namespace modules::chassis_mpc

#endif  // MODULES_AUTO_AIM_CHASSIS_MPC_HPP
