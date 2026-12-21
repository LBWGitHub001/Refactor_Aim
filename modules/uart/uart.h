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
///
/// 自动装配走 `Depends`，`init()` 再取兄弟收端。哨兵是 `ManualApplication`，
/// 同类型 USB 不能自动绑定依赖，因此保留注入收端的构造函数。
struct UartTxModule : tact::Module<
                        Host, tact::Listen<"AimCommand">,
                        tact::InPort<io::GimbalCommand, "AimCommand">, tact::Depends<UartRxDevice>>
{
  using Base = tact::Module<
    Host, tact::Listen<"AimCommand">, tact::InPort<io::GimbalCommand, "AimCommand">,
    tact::Depends<UartRxDevice>>;

  friend struct SendProcess<UartTxModule>;
  SendProcess<UartTxModule> send{*this};
  UartRxDevice * rx_ = nullptr;

  /// 自动装配：只接收宿主，初始化时从 Depends 取同一份口。
  ///
  /// @param parent 装配根
  explicit UartTxModule(Host & parent) : Base(parent) {}

  /// 手动装配：构造期注入收端，不依赖框架绑定 Depends。
  ///
  /// @param parent 装配根
  /// @param rx 串口收，底层口只由它打开和关闭
  explicit UartTxModule(Host & parent, UartRxDevice & rx) : Base(parent), rx_(&rx) {}
  UartTxModule(const UartTxModule &) = delete;
  UartTxModule & operator=(const UartTxModule &) = delete;
  ~UartTxModule() { this->request_stop(); }

  /// 自动装配路径在此绑定收端；手动装配已在构造时注入。
  void init() override
  {
    if (rx_ == nullptr) {
      rx_ = &this->getComponent<UartRxDevice>();
    }
  }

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
