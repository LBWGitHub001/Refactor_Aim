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
#include "Driver/serial_bus/uart_port.hpp"
#endif
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "modules/memory/chassis_state_memory.hpp"

namespace modules
{

/// UART Module。框架线程发规划命令；serialPro 自持线程收云台、底盘和裁判帧。
///
/// 无 OutPort。接收回调只写 GSM，插值由对应的 Memory 实现。
template <typename App>
struct UartModule
: tact::Module<App, tact::InputTrigger<PlanToUart>, tact::InPort<io::GimbalCommand, PlanToUart>>
{
  using Base =
    tact::Module<App, tact::InputTrigger<PlanToUart>, tact::InPort<io::GimbalCommand, PlanToUart>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using ParamsBus = tact::GlobalBus<io::UartParams, UartParamsTopic>;
  using GimbalBus = tact::GlobalBus<io::GimbalState, GimbalStateTopic>;
  using ChassisBus = tact::GlobalBus<io::ChassisState, ChassisStateTopic>;

  ParamsBus::ReadOnly params_;
  GimbalBus * gimbal_bus = nullptr;
  ChassisBus * chassis_bus = nullptr;

  tact::GlobalBus<io::ReferenceState, ReferenceStateTopic> * reference_bus = nullptr;

  explicit UartModule(App & parent) : Base(parent) {}
  UartModule(const UartModule &) = delete;
  UartModule & operator=(const UartModule &) = delete;
  ~UartModule() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    CREATE_GLOBAL_BUS(gimbal_bus);
    CREATE_GLOBAL_BUS(chassis_bus);
    CREATE_GLOBAL_BUS(reference_bus);
  }

#ifdef AUTO_AIM_WITH_IO
  /// 串口 ID 只负责解帧。新旧底盘固件的载荷含义相同，共用一个 GSM 时间表。
  void bind_receivers(io::UartPort & receiver)
  {
    receiver.registerCallback(io::GimbalMsg, [this](const io::GimbalToVision & msg) {
      inject_state(io::UartPort::make_state(msg));
    });
    const auto chassis = [this](const io::ChassisToVision & msg) {
      inject_chassis(io::UartPort::make_chassis_state(msg));
    };
    receiver.registerCallback(io::ChassisMsg, chassis);
    receiver.registerCallback(io::ChassisAccMsg, chassis);
    receiver.registerCallback(io::ReferenceMsg, [this](const io::ReferenceToVision & msg) {
      reference_bus->put(
        to_ts(std::chrono::steady_clock::now()), io::ReferenceState{msg.right_down != 0});
    });
  }
#endif

  /// 打开 serialPro 并起读线程。测试可以不调。
  void start()
  {
#ifdef AUTO_AIM_WITH_IO
    std::lock_guard<std::mutex> lock(mu_);
    if (port_ != nullptr) {
      return;
    }
    port_ = std::make_unique<io::UartPort>();
    bind_receivers(*port_);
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
    if (this->stopping()) return;
    last_sent_ = *cmd;
#ifdef AUTO_AIM_WITH_IO
    if (port_) {
      port_->write_command(*cmd);
      return;
    }
#endif
    // 仅离线测试保留发送历史，避免长时间运行不断增长。
    sent_.push_back(*cmd);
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
    if (port_) {
      last_sent_ = {};
      port_->write_command(last_sent_);
    }
    port_.reset();
#endif
  }

private:
  mutable std::mutex mu_;
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<io::UartPort> port_;
#endif
  io::GimbalCommand last_sent_{};
  std::vector<io::GimbalCommand> sent_;
};

}  // namespace modules

#endif  // MODULES_UART_UART_MODULE_HPP
