#include <omniscope/omniscope.hpp>

#include "application.hpp"
#include "tact/component/config_path.hpp"

int main(int argc, char ** argv)
{
  const auto path = tact::config_path(argc, argv, "configs/sentry_src.yaml");
  if (path.empty()) return 0;

  {
    auto_aim_debug_mpc::Application app(path);
    app.init();

    app.spin();
  }
  omniscope::shutdown();
  return 0;
}
