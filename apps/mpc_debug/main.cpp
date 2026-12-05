#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "application.hpp"
#include "tools/exiter.hpp"
#include "tools/yaml.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

int main(int argc, char * argv[])
{
  std::string config_path = std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml";
  bool info = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      std::printf("usage: mpc_debug [config.yaml] [--info]\n");
      return 0;
    }
    if (arg == "--info") {
      info = true;
      continue;
    }
    if (!arg.empty() && arg[0] != '-') {
      config_path = arg;
    }
  }

#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::init(tools::project_path(config_path));
#endif

  mpc_debug::Application app(tools::project_path(config_path));
  app.init();
  if (info) {
    std::cout << app.struct_info();
  }

  tools::Exiter exiter;
  app.camera.start();
  app.gimbal.start();
  std::thread spinner([&] { app.spin(); });
  while (!exiter.exit()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  app.request_stop();
  spinner.join();
  app.gimbal.send_zero();
#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::shutdown();
#endif
  return 0;
}
