#ifndef MODULES_STUB_CBOARD_DEVICE_HPP
#define MODULES_STUB_CBOARD_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <string>

#include "modules/bus_util.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/chassis.hpp"
#include "types/gimbal_pose.hpp"
#include "types/mode.hpp"

namespace modules
{
namespace stub
{

template <typename App>
struct CBoardDevice : tact::Device<App>
{
  using Base = tact::Device<App>;
  using typename Base::GlobalAccess;

  tact::GlobalBus<types::GimbalPose, PoseByTime> * gimbal = nullptr;
  tact::GlobalBus<types::Mode, ModeLatest> * mode_bus = nullptr;
  tact::GlobalBus<types::ChassisState, ChassisByTime> * chassis = nullptr;

  std::atomic<bool> pump{false};
  std::atomic<double> bullet_speed{23.0};
  std::atomic<int> mode{static_cast<int>(types::auto_aim)};
  std::atomic<int> pose_puts{0};

  explicit CBoardDevice(App & parent, std::string = {}) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(gimbal);
    CREATE_GLOBAL_BUS(mode_bus);
    CREATE_GLOBAL_BUS(chassis);
  }

  void spin_once() override
  {
    if (pump.load()) {
      publish_pose(std::chrono::steady_clock::now());
    }
  }

  void start() {}

  void publish_pose(std::chrono::steady_clock::time_point t)
  {
    types::GimbalPose pose;
    pose.q = Eigen::Quaterniond::Identity();
    pose.timestamp = t;
    pose.bullet_speed = bullet_speed.load();
    if (gimbal != nullptr) {
      gimbal->put(to_ts(t), pose);
    }
    put_latest(mode_bus, static_cast<types::Mode>(mode.load()));
    if (chassis != nullptr) {
      chassis->put(to_ts(t), types::ChassisState{});
    }
    pose_puts.fetch_add(1);
  }

  void inject_mode(types::Mode m) { mode.store(static_cast<int>(m)); }

  void send_command(const types::Command &) {}
};

}  // namespace stub
}  // namespace modules

#endif  // MODULES_STUB_CBOARD_DEVICE_HPP
