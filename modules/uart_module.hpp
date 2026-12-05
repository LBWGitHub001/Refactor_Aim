#ifndef MODULES_UART_MODULE_HPP
#define MODULES_UART_MODULE_HPP

#include <atomic>
#include <mutex>
#include <vector>

#include "modules/topics.hpp"
#include "tact/tact.hpp"


namespace modules
{

template <typename App, typename InTopic = AimToUart>
struct UartModule : tact::Module<
                      App,
                      tact::InputTrigger<InTopic>,
                      tact::InPort<CommandPacket, InTopic>>
{
  using Base =
    tact::Module<App, tact::InputTrigger<InTopic>, tact::InPort<CommandPacket, InTopic>>;
  using typename Base::Port;

  std::atomic<int> sent{0};

  explicit UartModule(App & parent) : Base(parent) {}

  CommandPacket last_sent() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return last_;
  }

  std::vector<CommandPacket> sent_log() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return log_;
  }

  void run() override
  {
    const CommandPacket * pkt = this->Port::template get<InTopic>();
    if (pkt == nullptr) {
      return;
    }
    this->parent().cboard.send_command(pkt->cmd);
    {
      std::lock_guard<std::mutex> lock(mu_);
      last_ = *pkt;
      log_.push_back(*pkt);
    }
    sent.fetch_add(1);
  }

 private:
  mutable std::mutex mu_;
  CommandPacket last_{};
  std::vector<CommandPacket> log_;
};

}  // namespace modules

#endif  // MODULES_UART_MODULE_HPP
