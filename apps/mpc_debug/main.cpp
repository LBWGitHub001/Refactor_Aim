#include <iostream>
#include <string>

#include "application.hpp"
#include "tact/component/config_path.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

int main(int argc, char * argv[])
{
  bool info = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--info") {
      info = true;
    }
  }
  const auto config_path =
    tact::config_path(argc, argv, std::string(AUTO_AIM_SOURCE_DIR) + "/configs/sentry.yaml");
  if (config_path.empty()) {
    return 0;
  }

  {
    mpc_debug::Application app(config_path);
    app.init();
    if (info) {
      std::cout << app.struct_info();
    }

    app.spin();
  }
#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::shutdown();
#endif
  return 0;
}
