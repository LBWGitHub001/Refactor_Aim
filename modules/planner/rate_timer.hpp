#ifndef MODULES_PLANNER_RATE_TIMER_HPP
#define MODULES_PLANNER_RATE_TIMER_HPP

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <mutex>

#include "tact/core/trigger/triggers.hpp"

namespace modules
{

/// 运行期可配置频率的固定节拍触发器（默认 500 Hz）。
/// 采用 steady_clock deadline 推进，避免周期随 run() 耗时漂移；
/// 不提供 static period()，避免与编译期 tact::Timer 概念混淆。
class RateTimer : public tact::SelfTrigger
{
public:
  static constexpr double kMinRateHz = 10.0;
  static constexpr double kMaxRateHz = 2000.0;

  RateTimer() = default;

  void set_rate_hz(double hz)
  {
    const double clamped = std::isfinite(hz) ? std::clamp(hz, kMinRateHz, kMaxRateHz) : 500.0;
    const auto us = std::max<std::int64_t>(500, std::llround(1e6 / clamped));
    {
      std::lock_guard<std::mutex> lock(mu_);
      period_us_.store(us, std::memory_order_release);
      next_deadline_ = std::chrono::steady_clock::time_point{};
      ++rate_gen_;
    }
    cv_.notify_all();
  }

  double rate_hz() const
  {
    const auto us = period_us_.load(std::memory_order_acquire);
    return us > 0 ? (1e6 / static_cast<double>(us)) : 0.0;
  }

  std::chrono::microseconds current_period() const
  {
    return std::chrono::microseconds(period_us_.load(std::memory_order_acquire));
  }

  void wait()
  {
    std::unique_lock<std::mutex> lock(mu_);
    if (stop_.load(std::memory_order_acquire)) return;

    const auto step = std::chrono::microseconds(period_us_.load(std::memory_order_acquire));
    const auto gen = rate_gen_;
    const auto now = std::chrono::steady_clock::now();

    if (
      next_deadline_ == std::chrono::steady_clock::time_point{} ||
      (now - next_deadline_) > step * 4) {
      next_deadline_ = now + step;
    } else {
      next_deadline_ += step;
    }

    if (next_deadline_ <= now) return;
    cv_.wait_until(lock, next_deadline_, [this, gen] {
      return stop_.load(std::memory_order_acquire) || rate_gen_ != gen;
    });
  }

  void request_stop()
  {
    {
      std::lock_guard<std::mutex> lock(mu_);
      ITrigger::request_stop();
    }
    cv_.notify_all();
  }

private:
  std::atomic<std::int64_t> period_us_{2000};
  std::mutex mu_;
  std::condition_variable cv_;
  std::chrono::steady_clock::time_point next_deadline_{};
  std::uint64_t rate_gen_{0};
};

}  // namespace modules

#endif  // MODULES_PLANNER_RATE_TIMER_HPP
