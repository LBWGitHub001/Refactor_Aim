#pragma once

#include "tact/component/application.hpp"
#ifdef AUTO_AIM_RUNTIME
#include "apps/exiter.hpp"
#endif

namespace apps
{
/// 统一管理进程退出信号。离线装配和结构导出不修改信号掩码。
class Application : public tact::Application<>
{
#ifdef AUTO_AIM_RUNTIME
public:
  /// 派生组件完成初始化后才开始监听，并在组件析构前回收线程。
  void spin() override
  {
    exiter_.listen(*this);
    try {
      tact::Application<>::spin();
    } catch (...) {
      exiter_.join();
      throw;
    }
    exiter_.join();
  }

private:
  Exiter exiter_;
#endif
};
}  // namespace apps
