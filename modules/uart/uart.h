#pragma once

#include <mutex>
#include <vector>

#include "devices/uart/uart_rx_device.hpp"
#include "modules/tact.hpp"
#include "modules/uart/send/process.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 串口发。框架线程等 `AimCommand` 门铃，对收端持有的同一份 `io::UartPort` 写出。
template <typename App>
struct UartTxModule
: tact::Module<App, tact::InputTrigger<AimCommand>, tact::InPort<io::GimbalCommand, AimCommand>>
{
  using Base =
    tact::Module<App, tact::InputTrigger<AimCommand>, tact::InPort<io::GimbalCommand, AimCommand>>;
  using typename Base::Port;

  friend struct SendProcess<UartTxModule>;
  SendProcess<UartTxModule> send{*this};
  UartRxDevice<App> & rx_;

  /// @param parent 装配根
  /// @param rx 串口收，底层口只由它打开和关闭
  explicit UartTxModule(App & parent, UartRxDevice<App> & rx) : Base(parent), rx_(rx) {}
  UartTxModule(const UartTxModule &) = delete;
  UartTxModule & operator=(const UartTxModule &) = delete;
  ~UartTxModule() { this->request_stop(); }

  /// 规划门铃：读最新命令，交给同一份口写出。
  void run() override;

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

private:
  mutable std::mutex mu_;
  io::GimbalCommand last_sent_{};
  std::vector<io::GimbalCommand> sent_;
};

}  // namespace modules

#include "uart.cpp"
