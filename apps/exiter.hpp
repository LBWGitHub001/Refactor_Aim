#pragma once

#include <pthread.h>
#include <signal.h>

#include <atomic>
#include <cerrno>
#include <system_error>
#include <thread>

#include "tact/component/application.hpp"

namespace apps
{
/// 在主线程构造并恢复信号掩码，工作线程继承屏蔽状态。
class Exiter final
{
public:
  Exiter()
  {
    sigemptyset(&signals_);
    sigaddset(&signals_, SIGINT);
    sigaddset(&signals_, SIGTERM);
    const int error = pthread_sigmask(SIG_BLOCK, &signals_, &previous_);
    if (error != 0) throw std::system_error(error, std::generic_category(), "pthread_sigmask");
  }

  Exiter(const Exiter &) = delete;
  Exiter & operator=(const Exiter &) = delete;

  /// 只在运行目标监听。初始化阶段收到的信号保持待处理，直到此处由 sigwait 取走。
  void listen(tact::Application<> & app)
  {
    closing_.store(false);
    listener_ = std::thread([this, &app] {
      bool requested = false;
      for (;;) {
        int signal = 0;
        const int error = sigwait(&signals_, &signal);
        if (closing_.load()) return;
        if (error == EINTR) continue;
        // 在普通线程中执行 TacT 的锁操作和设备回收。等待失败时也要安全停机。
        if (!requested) {
          requested = true;
          app.request_stop();
        }
        if (error != 0) return;
      }
    });
  }

  /// 主动停机时也能唤醒等待线程。定向信号不会发给其他工作线程。
  void join()
  {
    if (listener_.joinable()) {
      closing_.store(true);
      pthread_kill(listener_.native_handle(), SIGTERM);
      listener_.join();
    }
  }

  ~Exiter()
  {
    join();
    pthread_sigmask(SIG_SETMASK, &previous_, nullptr);
  }

private:
  sigset_t signals_{};
  sigset_t previous_{};
  std::atomic<bool> closing_{false};
  std::thread listener_;
};
}  // namespace apps
