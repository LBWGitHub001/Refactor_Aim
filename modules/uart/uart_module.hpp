#ifndef MODULES_UART_UART_MODULE_HPP
#define MODULES_UART_UART_MODULE_HPP

#include <chrono>
#include <cstdlib>
#include <exception>
#include <memory>
#include <mutex>
#include <vector>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif
#ifdef AUTO_AIM_WITH_IO
#include "modules/uart/uart_port.hpp"
#endif
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

/// UART Module。框架线程发规划命令；serialPro 自持线程收云台 / 底盘帧。
///
/// 无 OutPort。RX 只 `put` 进 GimbalStateMemory / ChassisStateMemory，不自己插值。
template <typename App>
struct UartModule : tact::Module<
                      App,
                      tact::InputTrigger<PlanToUart>,
                      tact::InPort<io::GimbalCommand, PlanToUart>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<PlanToUart>,
    tact::InPort<io::GimbalCommand, PlanToUart>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<io::UartParams, UartParamsTopic>;
  using GimbalBus = tact::GlobalBus<io::GimbalState, GimbalStateTopic>;
  using ChassisBus = tact::GlobalBus<io::ChassisState, ChassisStateTopic>;

  ParamsBus::ReadOnly params_;
  GimbalBus * gimbal_bus = nullptr;
  ChassisBus * chassis_bus = nullptr;

  /// @param parent 装配根
  explicit UartModule(App & parent) : Base(parent) {}
  UartModule(const UartModule &) = delete;
  UartModule & operator=(const UartModule &) = delete;
  ~UartModule() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    gimbal_bus = &this->parent().gimbal_states;
    chassis_bus = &this->parent().chassis_states;
  }

  /// 打开 serialPro 并起读线程。测试可以不调。
  void start()
  {
#ifdef AUTO_AIM_WITH_IO
    std::lock_guard<std::mutex> lock(mu_);
    if (port_ != nullptr) {
      return;
    }
    port_ = std::make_unique<UartPort>();
    port_->registerCallback(io::Recv_ID::GimbalMsg, [this](const io::GimbalToVision & msg) {
      on_gimbal_frame(msg);
    });
    port_->registerCallback(io::Recv_ID::ChassisMsg, [this](const io::ChassisToVision & msg) {
      on_chassis_frame(msg);
    });
    try {
      port_->open_and_spin(params_.value().com_port, params_.value().baud_rate);
    } catch (const std::exception & e) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("ERROR", "[Uart] Failed to open serial: {}", e.what());
#endif
      port_.reset();
      std::exit(1);
    }
#endif
  }

  /// 规划门铃：读最新命令，有口才写出。
  void run() override
  {
    const io::GimbalCommand * cmd = this->Port::template get<PlanToUart>();
    if (cmd == nullptr) {
      return;
    }
    std::lock_guard<std::mutex> lock(mu_);
    last_sent_ = *cmd;
    sent_.push_back(*cmd);
#ifdef AUTO_AIM_WITH_IO
    if (port_ != nullptr) {
      port_->write_command(*cmd);
    }
#endif
  }

  /// 测试用：没有硬件时往云台时间表写一拍。
  void inject_state(
    const io::GimbalState & state,
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
  {
    if (gimbal_bus != nullptr) {
      gimbal_bus->put(to_ts(t), state);
    }
  }

  /// 测试用：没有硬件时往底盘时间表写一拍。
  void inject_chassis(
    const io::ChassisState & state,
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
  {
    if (chassis_bus != nullptr) {
      chassis_bus->put(to_ts(t), state);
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
    Base::request_stop();
#ifdef AUTO_AIM_WITH_IO
    std::lock_guard<std::mutex> lock(mu_);
    port_.reset();
#endif
  }

  /// 退出时直接写零命令。此时框架线程已停，不走 Port。
  void send_zero()
  {
    io::GimbalCommand zero{};
    std::lock_guard<std::mutex> lock(mu_);
    last_sent_ = zero;
    sent_.push_back(zero);
#ifdef AUTO_AIM_WITH_IO
    if (port_ != nullptr) {
      port_->write_command(zero);
    }
#endif
  }

 private:
  void on_gimbal_frame(const io::GimbalToVision & msg)
  {
#ifdef AUTO_AIM_WITH_IO
    const io::GimbalState st = UartPort::make_state(msg);
#else
    const io::GimbalState st{};
    (void)msg;
#endif
    if (gimbal_bus != nullptr) {
      gimbal_bus->put(to_ts(std::chrono::steady_clock::now()), st);
    }
  }

  void on_chassis_frame(const io::ChassisToVision & msg)
  {
#ifdef AUTO_AIM_WITH_IO
    const io::ChassisState st = UartPort::make_chassis_state(msg);
#else
    const io::ChassisState st{};
    (void)msg;
#endif
    if (chassis_bus != nullptr) {
      chassis_bus->put(to_ts(std::chrono::steady_clock::now()), st);
    }
  }

  mutable std::mutex mu_;
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<UartPort> port_;
#endif
  io::GimbalCommand last_sent_{};
  std::vector<io::GimbalCommand> sent_;
};

}  // namespace modules

#endif  // MODULES_UART_UART_MODULE_HPP
