#include <exception>
#include <iostream>
#include <omniscope/omniscope.hpp>

#include "application.hpp"
#include "tact/component/config_path.hpp"

int main(int argc, char ** argv)
{
  const auto path = tact::config_path(argc, argv, "configs/sentry_src.yaml");
  if (path.empty()) return 0;

  int exit_code = 0;
  try {
    auto_aim_debug_mpc::Application app(path);
    app.init();

    app.spin();
  } catch (const std::exception & e) {
    std::cerr << "[auto_aim_debug_mpc] Fatal error: " << e.what() << '\n';
    exit_code = 1;
  }
  omniscope::shutdown();
  return exit_code;
}
