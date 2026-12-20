#include "application.hpp"
#include "tact/component/config_path.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

int main(int argc, char ** argv)
{
  const auto path = tact::config_path(argc, argv, "configs/sentry_src.yaml");
  if (path.empty()) return 0;

  {
    auto_aim_debug_mpc::Application app(path);
    app.init();
    app.spin();
  }
#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::shutdown();
#endif
  return 0;
}
