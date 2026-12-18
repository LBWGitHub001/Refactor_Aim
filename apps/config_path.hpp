#ifndef APPS_CONFIG_PATH_HPP
#define APPS_CONFIG_PATH_HPP

#include <string>

#include <opencv2/core.hpp>

#include "tools/yaml.hpp"

namespace apps
{

/// 统一解析入口的位置参数，供接收绝对路径和工程相对路径的组件共用。
/// @return 配置文件的绝对路径。请求帮助或缺少必填路径时打印用法并返回空串。
inline std::string config_path(int argc, char * argv[], const std::string & default_path)
{
  const std::string keys =
    "{help h usage ? | | 输出命令行参数说明}"
    "{@config-path | " +
    default_path + " | YAML 配置文件路径 }";
  cv::CommandLineParser cli(argc, argv, keys);
  const auto path = cli.get<std::string>(0);
  if (cli.has("help") || path.empty()) {
    cli.printMessage();
    return {};
  }
  return tools::project_path(path);
}

}  // namespace apps

#endif  // APPS_CONFIG_PATH_HPP
