#include <omniscope/omniscope.hpp>

#include "application.hpp"
#include "apps/config_path.hpp"

int main(int argc, char ** argv)
{
  const auto path = apps::config_path(argc, argv, "configs/sentry_src.yaml");
  if (path.empty()) return 0;

  {
    mt_auto_aim_debug::Application app(path);
    app.init();

    app.spin();
  }
  omniscope::shutdown();
  return 0;
}
