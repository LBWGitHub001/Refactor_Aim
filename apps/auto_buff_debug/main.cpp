#include <chrono>
#include <iostream>
#include <thread>

#include "application.hpp"
#include "apps/cli.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

int main(int argc, char * argv[])
{
  const auto cli = apps::parse_cli(
    argc, argv, std::string(AUTO_AIM_SOURCE_DIR) + "/configs/standard.yaml");
  if (cli.help) {
    apps::print_usage("auto_buff_debug");
    return 0;
  }

#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::init(cli.config_path);
#endif

  auto_buff_debug_app::Application app(cli.config_path);
  app.init();
  app.cboard.inject_mode(types::small_buff);

  if (cli.info) {
    std::cout << "struct_info:\n" << app.struct_info();
  }

  if (cli.spin) {
    app.camera.start();
    app.cboard.start();
    std::thread spinner([&] { app.spin(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    app.request_stop();
    spinner.join();
  } else {
    app.camera.pump = true;
    for (int i = 0; i < cli.ticks; ++i) {
      app.spin_once();
    }
  }

  std::printf(
    "frames=%d buff_det=%d buff_track=%d sent=%d\n", app.camera.next_id.load(),
    app.buff_detector.runs.load(), app.buff_tracker.runs.load(), app.uart.sent.load());
  return app.uart.sent.load() > 0 ? 0 : 1;
}
