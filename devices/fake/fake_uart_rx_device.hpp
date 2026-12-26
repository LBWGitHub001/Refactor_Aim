#ifndef DEVICES_FAKE_FAKE_UART_RX_DEVICE_HPP
#define DEVICES_FAKE_FAKE_UART_RX_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

#include "Driver/serial_bus/protocol.hpp"
#include "modules/memory/chassis_state_memory.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 假串口接收 Device：自有线程定时向 GimbalPose / ChassisState / RefereeState GSM 写入数据。
struct FakeUartRxDevice : tact::Device<Host>
{
  using Base = tact::Device<Host>;

  tact::GlobalRW<io::GimbalState, "GimbalPose"> gimbal_bus;
  tact::GlobalRW<io::ChassisState, "ChassisState"> chassis_bus;
  tact::GlobalRW<io::ReferenceState, "RefereeState"> reference_bus;

  explicit FakeUartRxDevice(Host & parent) : Base(parent) {}
  FakeUartRxDevice(const FakeUartRxDevice &) = delete;
  FakeUartRxDevice & operator=(const FakeUartRxDevice &) = delete;
  ~FakeUartRxDevice() override { stop(); }

  void init() override
  {
    this->InitBus(gimbal_bus, chassis_bus, reference_bus);
    running_.store(true);
    thread_ = std::thread([this] {
      int tick = 0;
      while (running_.load()) {
        const auto now = std::chrono::steady_clock::now();
        io::GimbalState gs{};
        gs.yaw = 0.05f * std::sin(0.05f * static_cast<float>(tick));
        gs.pitch = 0.0f;
        gimbal_bus.put(to_ts(now), gs);

        io::ReferenceState rs{};
        reference_bus.put(to_ts(now), rs);

        ++tick;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    });
  }

  void stop()
  {
    running_.store(false);
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  std::atomic<bool> running_{false};
  std::thread thread_;
};

}  // namespace modules

#endif  // DEVICES_FAKE_FAKE_UART_RX_DEVICE_HPP
