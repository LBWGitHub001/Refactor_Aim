#ifndef MODULES_UART_UART_MODULE_HPP
#define MODULES_UART_UART_MODULE_HPP

#include <chrono>
#include <cstdlib>
#include <exception>
#include <memory>
#include <mutex>
#include <tuple>
#include <vector>

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif
#ifdef AUTO_AIM_WITH_IO
#include "modules/uart/uart_port.hpp"
#endif
#include "modules/gimbal_link.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "tools/thread_safe_queue.hpp"

namespace modules
{

/// UART Module。框架线程发规划命令；serialPro 自持线程收云台帧。
///
/// 无 OutPort。RX 写 `GimbalStateLatest` 并入队供 `q(t)`。跟踪只看见 `GimbalLink::q`。
template <typename App>
struct UartModule : tact::Module<
                      App,
                      tact::InputTrigger<PlanToUart>,
                      tact::InPort<io::GimbalCommand, PlanToUart>>,
                    io::GimbalLink
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<PlanToUart>,
    tact::InPort<io::GimbalCommand, PlanToUart>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<io::UartParams, UartParamsTopic>;
  using StateBus = tact::GlobalBus<io::GimbalState, GimbalStateLatest>;

  ParamsBus::ReadOnly params_;
  StateBus * state_bus = nullptr;

  /// @param parent 装配根
  explicit UartModule(App & parent) : Base(parent) {}
  UartModule(const UartModule &) = delete;
  UartModule & operator=(const UartModule &) = delete;
  ~UartModule() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
    CREATE_GLOBAL_BUS(state_bus);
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

  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t) override
  {
    {
      std::lock_guard<std::mutex> lock(mu_);
      q_log_.push_back(t);
#ifdef AUTO_AIM_WITH_IO
      if (port_ == nullptr) {
        return q_override_;
      }
#else
      return q_override_;
#endif
    }
#ifdef AUTO_AIM_WITH_IO
    return UartPort::interpolate_q(rx_queue_, t);
#endif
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
    rx_queue_.push({msg, std::chrono::steady_clock::now()});
#ifdef AUTO_AIM_WITH_IO
    const io::GimbalState st = UartPort::make_state(msg);
#else
    const io::GimbalState st{};
#endif
    if (state_bus != nullptr) {
      state_bus->put(to_ts(std::chrono::steady_clock::now()), st);
    }
  }

  mutable std::mutex mu_;
#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<UartPort> port_;
#endif
  tools::ThreadSafeQueue<std::tuple<io::GimbalToVision, std::chrono::steady_clock::time_point>>
    rx_queue_{1000};
  io::GimbalCommand last_sent_{};
  std::vector<io::GimbalCommand> sent_;
  std::vector<std::chrono::steady_clock::time_point> q_log_;
  Eigen::Quaterniond q_override_{Eigen::Quaterniond::Identity()};
};

}  // namespace modules

#endif  // MODULES_UART_UART_MODULE_HPP
