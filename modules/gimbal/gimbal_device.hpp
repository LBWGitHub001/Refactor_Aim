#ifndef MODULES_GIMBAL_GIMBAL_DEVICE_HPP
#define MODULES_GIMBAL_GIMBAL_DEVICE_HPP

#include <chrono>
#include <memory>
#include <mutex>
#include <vector>

#include "modules/gimbal/gimbal.hpp"
#include "modules/gimbal_link.hpp"
#include "modules/topics.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 云台 Device。串口读线程在 `io::Gimbal` 里；状态写入 GlobalBus。
/// 跟踪 / 规划只看见 `GimbalLink`，不 include 本头。
template <typename App>
struct GimbalDevice : tact::Device<App>, io::GimbalLink
{
  using Base = tact::Device<App>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<io::GimbalParams, GimbalParamsTopic>;
  using StateBus = tact::GlobalBus<io::GimbalState, GimbalStateLatest>;

  ParamsBus::ReadOnly params_;
  StateBus * state_bus = nullptr;

  /// @param parent 装配根
  explicit GimbalDevice(App & parent) : Base(parent) {}
  GimbalDevice(const GimbalDevice &) = delete;
  GimbalDevice & operator=(const GimbalDevice &) = delete;
  ~GimbalDevice() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    CREATE_GLOBAL_BUS(state_bus);
  }

  void start()
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (impl_ != nullptr) {
      return;
    }
    impl_ = std::make_unique<io::Gimbal>(params_.value());
    impl_->set_state_listener([this](const io::GimbalState & state) {
      if (state_bus != nullptr) {
        state_bus->put(to_ts(std::chrono::steady_clock::now()), state);
      }
    });
  }

  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t) override
  {
    std::lock_guard<std::mutex> lock(mu_);
    q_log_.push_back(t);
    if (impl_ == nullptr) {
      return q_override_;
    }
    return impl_->q(t);
  }

  /// 测试用：没有硬件时往状态总线写一拍。
  void inject_state(const io::GimbalState & state)
  {
    if (state_bus != nullptr) {
      state_bus->put(to_ts(std::chrono::steady_clock::now()), state);
    }
  }

  std::vector<std::chrono::steady_clock::time_point> q_log() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return q_log_;
  }

  void set_q_override(const Eigen::Quaterniond & q) { q_override_ = q; }

  void send(const io::GimbalCommand & command) override
  {
    std::lock_guard<std::mutex> lock(mu_);
    last_sent_ = command;
    sent_.push_back(command);
    if (impl_ != nullptr) {
      impl_->send(command);
    }
  }

  io::GimbalCommand last_sent() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return last_sent_;
  }

  std::vector<io::GimbalCommand> sent_log() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return sent_;
  }

  void request_stop() override
  {
    tact::IPlugin::request_stop();
    std::lock_guard<std::mutex> lock(mu_);
    impl_.reset();
  }

  void send_zero()
  {
    send(io::GimbalCommand{});
  }

 private:
  mutable std::mutex mu_;
  std::unique_ptr<io::Gimbal> impl_;
  io::GimbalCommand last_sent_{};
  std::vector<io::GimbalCommand> sent_;
  std::vector<std::chrono::steady_clock::time_point> q_log_;
  Eigen::Quaterniond q_override_{Eigen::Quaterniond::Identity()};
};

}  // namespace modules

#endif  // MODULES_GIMBAL_GIMBAL_DEVICE_HPP
