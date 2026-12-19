#include <pthread.h>
#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <stdexcept>
#include <thread>

#include "apps/application.hpp"
#include "tact/component/application.hpp"

namespace
{
/// 记录停机传播次数，验证回调不在主线程中运行。
struct Application : apps::Application
{
  std::thread::id main_thread = std::this_thread::get_id();
  std::atomic<int> calls{0};
  std::atomic<bool> from_listener{false};

  void request_stop() override
  {
    from_listener.store(std::this_thread::get_id() != main_thread);
    ++calls;
    tact::Application<>::request_stop();
  }
};

/// 检查当前线程是否屏蔽指定信号。
bool Blocked(int signal)
{
  sigset_t mask{};
  if (pthread_sigmask(SIG_BLOCK, nullptr, &mask) != 0) throw std::runtime_error("读取信号掩码失败");
  return sigismember(&mask, signal) == 1;
}
}  // namespace

int main()
{
  const bool interrupt = Blocked(SIGINT);
  const bool terminate = Blocked(SIGTERM);
  // 仅初始化时也必须恢复调用者的信号掩码。
  {
    Application app;
    app.init();
    if (app.calls != 0) return 6;
  }
  if (Blocked(SIGINT) != interrupt || Blocked(SIGTERM) != terminate) return 7;
  for (int signal : {SIGINT, SIGTERM}) {
    {
      Application app;
      if (!Blocked(SIGINT) || !Blocked(SIGTERM)) return 1;
      // 模拟初始化期间到达的信号，以及运行时从另一个线程发送的信号。
      if (signal == SIGINT && kill(getpid(), signal) != 0) return 2;
      app.init();
      std::thread sender;
      if (signal == SIGTERM) sender = std::thread([signal] { kill(getpid(), signal); });
      app.spin();
      if (sender.joinable()) sender.join();
      if (!app.from_listener || app.calls != 1) return 3;
    }
    if (Blocked(SIGINT) != interrupt || Blocked(SIGTERM) != terminate) return 4;
  }
  // 应用自主停机时，没有外部信号也必须能回收监听线程。
  Application app;
  app.init();
  app.request_stop();
  app.spin();
  return app.calls == 1 && !app.from_listener ? 0 : 5;
}
