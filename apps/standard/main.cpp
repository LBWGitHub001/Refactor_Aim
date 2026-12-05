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
    apps::print_usage("standard");
    return 0;
  }

#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::init(cli.config_path);
#endif

  standard_app::Application app(cli.config_path);
  app.init();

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

  const auto last = app.uart.last_sent();
  std::printf(
    "frames=%d detector=%d tracker=%d aim=%d sent=%d last(frame=%d control=%d shoot=%d yaw=%.3f pitch=%.3f)\n",
    app.camera.next_id.load(), app.detector.runs.load(), app.tracker.runs.load(),
    app.aim.runs.load(), app.uart.sent.load(), last.frame_id, last.cmd.control ? 1 : 0,
    last.cmd.shoot ? 1 : 0, last.cmd.yaw, last.cmd.pitch);

  return app.uart.sent.load() > 0 ? 0 : 1;
}
