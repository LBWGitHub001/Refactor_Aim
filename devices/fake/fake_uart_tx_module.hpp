#ifndef DEVICES_FAKE_FAKE_UART_TX_MODULE_HPP
#define DEVICES_FAKE_FAKE_UART_TX_MODULE_HPP

#include <atomic>

#include "Driver/serial_bus/protocol.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 假串口发送 Module：接收 `AimCommand` 并计数，不访问真实串口。
struct FakeUartTxModule
: tact::Module<Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">>
{
  using Base =
    tact::Module<Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">>;

  explicit FakeUartTxModule(Host & parent) : Base(parent) {}

  void run() override
  {
    if (this->template get<"AimCommand">() != nullptr) {
      received_.fetch_add(1);
    }
  }

  int received_count() const { return received_.load(); }

private:
  std::atomic<int> received_{0};
};

}  // namespace modules

#endif  // DEVICES_FAKE_FAKE_UART_TX_MODULE_HPP
