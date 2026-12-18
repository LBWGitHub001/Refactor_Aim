#include <chrono>
#include <thread>

#include <omniscope/omniscope.hpp>

#include "application.hpp"
#include "apps/config_path.hpp"
#include "tools/exiter.hpp"

int main(int argc, char ** argv)
{
  const auto path = apps::config_path(argc, argv, "configs/sentry_src.yaml");
  if (path.empty()) return 0;

  tools::Exiter exiter;
  omniscope::init(path);
  {
    auto_aim_debug_mpc::Application app(path);
    app.init();
    app.tracking.start(app.config_path);
    app.planning.start(app.config_path);
    app.uart.start();
    app.camera.start();

    std::thread spinner([&] { app.spin(); });
    while (!exiter.exit()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    app.request_stop();
    spinner.join();
  }
  omniscope::shutdown();
  return 0;
}
