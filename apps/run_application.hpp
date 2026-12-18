#ifndef APPS_RUN_APPLICATION_HPP
#define APPS_RUN_APPLICATION_HPP

#include <chrono>
#include <thread>

#include <omniscope/omniscope.hpp>

#include "apps/config_path.hpp"
#include "tools/exiter.hpp"

namespace apps
{

/// 设备只在运行入口启动，结构图导出仅构造并初始化组件树。
template <typename Application>
int run_application(int argc, char ** argv, const std::string & default_path)
{
  const auto path = config_path(argc, argv, default_path);
  if (path.empty()) {
    return 0;
  }
  tools::Exiter exiter;
  omniscope::init(path);
  {
    Application app(path);
    app.init();
    app.start();
    std::thread spinner([&] { app.spin(); });
    while (!exiter.exit()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    app.request_stop();
    spinner.join();
    app.finish();
  }
  omniscope::shutdown();
  return 0;
}

}  // namespace apps

#endif  // APPS_RUN_APPLICATION_HPP
