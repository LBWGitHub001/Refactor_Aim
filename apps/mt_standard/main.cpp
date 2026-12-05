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
    apps::print_usage("mt_standard");
    return 0;
  }

#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::init(cli.config_path);
#endif

  mt_standard_app::Application app(cli.config_path);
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
    app.cboard.inject_mode(types::auto_aim);
    for (int i = 0; i < cli.ticks; ++i) {
      app.spin_once();
    }
  }

  std::printf(
    "frames=%d aim_route=%d buff_route=%d detector=%d buff_det=%d sent=%d\n",
    app.camera.next_id.load(), app.camera_switch.to_aim.load(), app.camera_switch.to_buff.load(),
    app.detector.runs.load(), app.buff_detector.runs.load(), app.uart.sent.load());

  return app.uart.sent.load() > 0 ? 0 : 1;
}
