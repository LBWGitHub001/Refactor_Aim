#ifndef CALIBRATION__EXITER_HPP
#define CALIBRATION__EXITER_HPP

#include <atomic>
#include <csignal>

namespace tools
{
class Exiter
{
public:
  Exiter()
  {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
  }

  bool exit() const { return exit_.load(std::memory_order_relaxed); }

private:
  static void handle_signal(int) { exit_.store(true, std::memory_order_relaxed); }
  inline static std::atomic<bool> exit_{false};
};

}  // namespace tools

#endif  // CALIBRATION__EXITER_HPP
