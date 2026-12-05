#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "modules/gimbal_link.hpp"
#include "gimbal_params.hpp"
#include "protocol.hpp"
#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{

class Gimbal : public GimbalLink
{
 public:
  explicit Gimbal(const GimbalParams & params);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t) override;

  void send(const GimbalCommand & command) override;
  void send(VisionToGimbal msg);

  /// Device 用来把每一拍状态 put 到总线。
  void set_state_listener(std::function<void(const GimbalState &)> listener);

 private:
  serial::Serial serial_;
  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;
  std::function<void(const GimbalState &)> on_state_;

  GimbalToVision rx_data_{};
  VisionToGimbal tx_data_{};

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_{};
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  bool read_bytes(uint8_t * buffer, size_t size);
  void read_thread();
  void reconnect();
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
