#ifndef MODULES_DEVICES_CBOARD_DEVICE_HPP
#define MODULES_DEVICES_CBOARD_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "io/cboard.hpp"
#include "modules/bus_util.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/chassis.hpp"
#include "types/command.hpp"
#include "types/gimbal_pose.hpp"
#include "types/mode.hpp"

namespace modules
{
namespace devices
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

  explicit CBoardDevice(App & parent, std::string config_path = {})
  : Base(parent), config_path_(std::move(config_path))
  {}

  CBoardDevice(const CBoardDevice &) = delete;
  CBoardDevice & operator=(const CBoardDevice &) = delete;

  ~CBoardDevice() { request_stop(); }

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

  void start()
  {
    std::lock_guard<std::mutex> lock(join_mu_);
    if (impl_ == nullptr && !config_path_.empty()) {
      impl_ = std::make_unique<io::CBoard>(config_path_);
    }
    if (worker_.joinable()) {
      return;
    }
    worker_ = std::thread([this] {
      while (!this->stopping()) {
        publish_pose(std::chrono::steady_clock::now());
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    });
  }

  void publish_pose(std::chrono::steady_clock::time_point t)
  {
    types::GimbalPose pose;
    pose.timestamp = t;
    if (impl_ != nullptr) {
      pose.q = impl_->imu_at(t);
      pose.bullet_speed = impl_->bullet_speed;
      bullet_speed.store(impl_->bullet_speed);
      mode.store(static_cast<int>(impl_->mode));
    } else {
      pose.q = Eigen::Quaterniond::Identity();
      pose.bullet_speed = bullet_speed.load();
    }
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

  void send_command(const types::Command & cmd)
  {
    if (impl_ != nullptr) {
      impl_->send(cmd);
    }
  }

  void request_stop() override
  {
    tact::IPlugin::request_stop();
    std::lock_guard<std::mutex> lock(join_mu_);
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  std::string config_path_;
  std::unique_ptr<io::CBoard> impl_;
  std::mutex join_mu_;
  std::thread worker_;
};

}  // namespace devices
}  // namespace modules

#endif  // MODULES_DEVICES_CBOARD_DEVICE_HPP
