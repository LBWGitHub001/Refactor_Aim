#ifndef DEVICES_UART_UART_RX_DEVICE_HPP
#define DEVICES_UART_UART_RX_DEVICE_HPP

#include <chrono>
#include <cstdlib>
#include <exception>
#include <memory>
#include <mutex>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif
#ifdef AUTO_AIM_WITH_IO
#include "Driver/serial_bus/uart_port.hpp"
#endif
#include "modules/memory/chassis_state_memory.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 串口收。持有唯一的 `io::UartPort`，自持读线程只写云台、底盘和裁判 GSM。
///
/// 无 Trigger、无 Port。打开和关闭只走本组件。发端对同一份口 `write_command`。
template <typename App>
struct UartRxDevice : tact::Device<App>
{
  using Base = tact::Device<App>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTopic>;
  using GimbalBus = tact::GlobalBus<io::GimbalState, GimbalPose>;
  using ChassisBus = tact::GlobalBus<io::ChassisState, ChassisState>;

  TableBus::ReadOnly table_;
  GimbalBus * gimbal_bus = nullptr;
  ChassisBus * chassis_bus = nullptr;
  tact::GlobalBus<io::ReferenceState, RefereeState> * reference_bus = nullptr;

  /// @param parent 装配根
  explicit UartRxDevice(App & parent) : Base(parent)
  {
#ifdef AUTO_AIM_WITH_IO
    port_ = std::make_unique<io::UartPort>();
#endif
  }
  UartRxDevice(const UartRxDevice &) = delete;
  UartRxDevice & operator=(const UartRxDevice &) = delete;
  ~UartRxDevice() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
    CREATE_GLOBAL_BUS(gimbal_bus);
    CREATE_GLOBAL_BUS(chassis_bus);
    CREATE_GLOBAL_BUS(reference_bus);
    this->template mark_global_write<io::GimbalState, GimbalPose>();
    this->template mark_global_write<io::ChassisState, ChassisState>();
    this->template mark_global_write<io::ReferenceState, RefereeState>();
#if defined(AUTO_AIM_WITH_IO) && (defined(AUTO_AIM_RUNTIME) || defined(AUTO_AIM_UART_TEST))
    open_port();
#endif
  }

#ifdef AUTO_AIM_WITH_IO
  /// 发端绑定同一份口。打开、停机写零命令和关闭只由本 Device 执行。
  io::UartPort & port() { return *port_; }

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

  /// 发端写入同一份口。只在 `open_and_spin` 成功后写出；否则发端记日志。
  ///
  /// @param command 规划给出的弧度命令
  /// @return 已交给 `UartPort::write_command`
  bool write_command(const io::GimbalCommand & command)
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (!opened_) return false;
    port_->write_command(command);
    return true;
  }
#endif

  /// 测试用：没有硬件时往云台时间表写一拍。
  void inject_state(
    const io::GimbalState & state,
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
  {
    gimbal_bus->put(to_ts(t), state);
  }

  /// 测试用：没有硬件时往底盘时间表写一拍。
  void inject_chassis(
    const io::ChassisState & state,
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
  {
    chassis_bus->put(to_ts(t), state);
  }

  void request_stop() override
  {
    tact::IPlugin::request_stop();
#ifdef AUTO_AIM_WITH_IO
    std::lock_guard<std::mutex> lock(mu_);
    if (opened_) {
      port_->write_command({});
      opened_ = false;
    }
    port_.reset();
#endif
  }

private:
#ifdef AUTO_AIM_WITH_IO
  /// 绑定接收回调后启动串口读线程。
  void open_port()
  {
    bind_receivers(*port_);
    try {
      const auto uart = assemble_uart(table_.value());
      port_->open_and_spin(uart.com_port, uart.baud_rate);
      opened_ = true;
    } catch (const std::exception & e) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("ERROR", "[Uart] Failed to open serial: {}", e.what());
#endif
      port_.reset();
      std::exit(1);
    }
  }

  std::mutex mu_;
  std::unique_ptr<io::UartPort> port_;
  bool opened_ = false;
#endif
};

}  // namespace modules

#endif  // DEVICES_UART_UART_RX_DEVICE_HPP
