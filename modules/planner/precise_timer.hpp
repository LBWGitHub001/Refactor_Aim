#ifndef MODULES_PLANNER_PRECISE_TIMER_HPP
#define MODULES_PLANNER_PRECISE_TIMER_HPP

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>

#include "tact/core/trigger/triggers.hpp"

namespace modules
{

/// 编译期固定周期高精度触发器（默认 2000us / 500Hz，末段 150us 精自旋）。
/// 采用单调高精时钟 `steady_clock` 绝对 deadline 推进 + 两阶段混合等待：
///   1. 粗睡阶段：`cv_.wait_until(next_deadline - SpinMarginUs)`，低 CPU 占用且响应 `request_stop()`；
///   2. 精自旋阶段：释放锁后在最后 `SpinMarginUs` 内自旋至 `next_deadline`，将唤醒抖动收敛到微秒级。
template <std::int64_t PeriodUs = 2000, std::int64_t SpinMarginUs = 150>
class PreciseTimer : public tact::SelfTrigger
{
  static_assert(PeriodUs > 0, "PreciseTimer PeriodUs must be positive");
  static_assert(SpinMarginUs >= 0, "PreciseTimer SpinMarginUs must be non-negative");
  static_assert(SpinMarginUs < PeriodUs, "PreciseTimer SpinMarginUs must be less than PeriodUs");

public:
  using Clock = std::chrono::steady_clock;
  using duration = std::chrono::microseconds;

  static constexpr duration period() { return duration{PeriodUs}; }
  static constexpr double rate_hz() { return 1e6 / static_cast<double>(PeriodUs); }

  PreciseTimer() = default;

  void wait()
  {
    constexpr auto kPeriod = duration{PeriodUs};
    constexpr auto kSpinMargin = duration{SpinMarginUs};

    Clock::time_point target;
    {
      std::unique_lock<std::mutex> lock(mu_);
      if (stop_.load(std::memory_order_acquire)) return;

      const auto now = Clock::now();
      if (next_deadline_ == Clock::time_point{} || (now - next_deadline_) > kPeriod * 4) {
        next_deadline_ = now + kPeriod;
      } else {
        next_deadline_ += kPeriod;
      }
      target = next_deadline_;

      if (target <= now) return;

      const auto coarse_deadline = target - kSpinMargin;
      if (coarse_deadline > now) {
        cv_.wait_until(
          lock, coarse_deadline, [this] { return stop_.load(std::memory_order_acquire); });
        if (stop_.load(std::memory_order_acquire)) return;
      }
    }

    if constexpr (SpinMarginUs > 0) {
      while (!stop_.load(std::memory_order_acquire) && Clock::now() < target) {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
        __builtin_ia32_pause();
#elif defined(__aarch64__) || defined(__arm__)
        asm volatile("yield" ::: "memory");
#endif
      }
    }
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
  std::mutex mu_;
  std::condition_variable cv_;
  Clock::time_point next_deadline_{};
};

}  // namespace modules

#endif  // MODULES_PLANNER_PRECISE_TIMER_HPP
