#include <cstdio>
#include <cstdlib>
#include <string>

#include "application.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace
{
void print_usage(const char * prog)
{
  std::fprintf(
    stderr,
    "usage: %s <file.rlog> [config.yaml] [--speed <v>] [--loop] [--stream <name>] "
    "[--resize <WxH>]\n"
    "  --speed <v>      playback speed (default: 1.0, <= 0 for max speed)\n"
    "  --loop           loop playback indefinitely\n"
    "  --stream <name>  image stream name (default: auto raw > detect > camera > reprojection)\n"
    "  --resize <WxH>   optional resize decoded image back to calibration size\n",
    prog);
}

bool parse_resize(const std::string & spec, int & w, int & h)
{
  const auto pos = spec.find_first_of("xX");
  if (pos == std::string::npos) return false;
  try {
    w = std::stoi(spec.substr(0, pos));
    h = std::stoi(spec.substr(pos + 1));
    return w > 0 && h > 0;
  } catch (...) {
    return false;
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path = "configs/robot.template.yaml";
  modules::RlogReplayOptions replay;
  int positional = 0;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help" || arg == "-?") {
      print_usage(argv[0]);
      return 0;
    } else if (arg == "--speed" && i + 1 < argc) {
      replay.speed = std::stod(argv[++i]);
      replay.has_speed_override = true;
    } else if (arg == "--loop") {
      replay.loop = true;
      replay.has_loop_override = true;
    } else if (arg == "--stream" && i + 1 < argc) {
      replay.image_stream = argv[++i];
    } else if (arg == "--resize" && i + 1 < argc) {
      if (!parse_resize(argv[++i], replay.resize_width, replay.resize_height)) {
        std::fprintf(stderr, "invalid --resize format, expected WxH\n");
        return 1;
      }
    } else if (!arg.empty() && arg.front() == '-') {
      std::fprintf(stderr, "unknown option: %s\n", arg.c_str());
      print_usage(argv[0]);
      return 1;
    } else {
      if (positional == 0) {
        if (arg.size() >= 5 && (arg.substr(arg.size() - 5) == ".yaml" || arg.substr(arg.size() - 4) == ".yml")) {
          config_path = arg;
        } else {
          replay.path = arg;
        }
      } else if (positional == 1) {
        config_path = arg;
      } else {
        std::fprintf(stderr, "unexpected positional argument: %s\n", arg.c_str());
        print_usage(argv[0]);
        return 1;
      }
      ++positional;
    }
  }

  modules::RlogReplayStats st{};
  std::uint64_t cmd_count = 0;
  {
    offline_debug::Application app(config_path, replay);
    app.init();
    app.spin();
    st = app.template getComponent<modules::RlogSource>().stats();
    cmd_count = app.template getComponent<offline_debug::OfflineCommandSink>().count();
  }
#ifdef AUTO_AIM_WITH_OMNISCOPE
  omniscope::shutdown();
#endif

  std::fprintf(
    stderr,
    "[offline_debug] Done: images=%llu json=%llu gimbal=%llu chassis=%llu referee=%llu cmds=%llu\n",
    static_cast<unsigned long long>(st.image_count),
    static_cast<unsigned long long>(st.json_count),
    static_cast<unsigned long long>(st.gimbal_count),
    static_cast<unsigned long long>(st.chassis_count),
    static_cast<unsigned long long>(st.referee_count),
    static_cast<unsigned long long>(cmd_count));
  return 0;
}
