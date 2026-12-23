#pragma once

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
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/tf/frames.hpp"
#include "modules/uart/send/process.hpp"
#include "modules/uart/topics.hpp"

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
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;
  using GimbalBus = tact::GlobalBus<io::GimbalState, GimbalStateTopic>;
  using ChassisBus = tact::GlobalBus<io::ChassisState, ChassisStateTopic>;
  using ReferenceBus = tact::GlobalBus<io::ReferenceState, ReferenceStateTopic>;
  using ImuTfWriter = typename tact::tf::TransformBus<EdgeImuAbsImuBody>::WriteOnly;

  TableBus::ReadOnly table_;
  GimbalBus::WriteOnly gimbal_bus;
  ChassisBus::WriteOnly chassis_bus;
  ReferenceBus::WriteOnly reference_bus;
  ImuTfWriter tf_imu_writer_;

  SendProcess<UartModule> send{*this};

  explicit UartModule(App & parent) : Base(parent) {}
  UartModule(const UartModule &) = delete;
  UartModule & operator=(const UartModule &) = delete;
  ~UartModule() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
    gimbal_bus = this->GlobalAccess::template CreateGlobalBus<io::GimbalState, GimbalStateTopic>();
    chassis_bus =
      this->GlobalAccess::template CreateGlobalBus<io::ChassisState, ChassisStateTopic>();
    reference_bus =
      this->GlobalAccess::template CreateGlobalBus<io::ReferenceState, ReferenceStateTopic>();
    tf_imu_writer_ = tact::tf::transform_writer<EdgeImuAbsImuBody>(this->parent());
#if defined(AUTO_AIM_WITH_IO) && (defined(AUTO_AIM_RUNTIME) || defined(AUTO_AIM_UART_TEST))
    open_port();
#endif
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
      if (reference_bus.valid()) {
        reference_bus.put(
          to_ts(std::chrono::steady_clock::now()), io::ReferenceState{msg.right_down != 0});
      }
    });
  }
#endif

private:
  /// 绑定接收回调后启动串口读线程。打开失败时抛出异常以便顶层栈展开与优雅清理。
  void open_port()
  {
#ifdef AUTO_AIM_WITH_IO
    std::lock_guard<std::mutex> lock(mu_);
    if (port_ != nullptr) {
      return;
    }
    port_ = std::make_unique<io::UartPort>();
    bind_receivers(*port_);
    try {
      const auto uart = assemble_uart(table_.value());
      port_->open_and_spin(uart.com_port, uart.baud_rate);
    } catch (const std::exception & e) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("ERROR", "[Uart] Failed to open serial: {}", e.what());
#endif
      port_.reset();
      throw;
    }
#endif
  }

public:
  /// 规划门铃：读最新命令，有口才写出。
  void run() override;

  /// 受控发送接口，供 SendProcess 调用，避免 friend 破坏封装。
  void send_command(const io::GimbalCommand & command)
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (this->stopping()) return;
    last_sent_ = command;
#ifdef AUTO_AIM_WITH_IO
    if (port_) {
      port_->write_command(command);
      return;
    }
#endif
    // 仅离线测试保留发送历史，避免长时间运行不断增长。
    sent_.push_back(command);
  }

  /// 测试用：没有硬件时往云台时间表写一拍。
  void inject_state(
    const io::GimbalState & state,
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
  {
    const auto ts = to_ts(t);
    if (gimbal_bus.valid()) {
      gimbal_bus.put(ts, state);
    }
    if (tf_imu_writer_.valid()) {
      tf_imu_writer_.put(ts, tact::tf::Transform(state.q.normalized(), Eigen::Vector3d::Zero()));
    }
  }

  /// 测试用：没有硬件时往底盘时间表写一拍。
  void inject_chassis(
    const io::ChassisState & state,
    std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
  {
    if (chassis_bus.valid()) {
      chassis_bus.put(to_ts(t), state);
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

#include "uart.cpp"
