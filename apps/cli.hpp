#ifndef APPS_CLI_HPP
#define APPS_CLI_HPP

#include <cstdio>
#include <string>

namespace apps
{

struct Cli
{
  std::string config_path;
  int ticks = 8;
  bool spin = false;
  bool info = false;
  bool help = false;
};

inline void print_usage(const char * name)
{
  std::printf(
    "usage: %s [config.yaml] [--ticks N] [--spin] [--info]\n"
    "  --ticks N    spin_once N 拍后退出（默认 8）\n"
    "  --spin       开设备线程与框架线程，跑到 Ctrl-C\n"
    "  --info       打印 struct_info\n",
    name);
}

inline Cli parse_cli(int argc, char * argv[], const std::string & default_config)
{
  Cli cli;
  cli.config_path = default_config;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      cli.help = true;
      continue;
    }
    if (arg == "--spin") {
      cli.spin = true;
      continue;
    }
    if (arg == "--info") {
      cli.info = true;
      continue;
    }
    if (arg == "--ticks" && i + 1 < argc) {
      cli.ticks = std::stoi(argv[++i]);
      continue;
    }
    if (!arg.empty() && arg[0] != '-') {
      cli.config_path = arg;
      continue;
    }
    std::fprintf(stderr, "unknown argument: %s\n", arg.c_str());
    cli.help = true;
  }
  return cli;
}

}  // namespace apps

#endif  // APPS_CLI_HPP
