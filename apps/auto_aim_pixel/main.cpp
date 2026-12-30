#include "application.hpp"
#include "tools/yaml.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

int main(int argc, char ** argv)
{
  const auto path = tools::resolve_app_config_path(argc, argv, tools::default_robot_config_path());
  if (path.empty()) return 0;

  {
    auto_aim_pixel::Application app(path);
    app.init();
    app.spin();
  }
#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::shutdown();
#endif
  return 0;
}
