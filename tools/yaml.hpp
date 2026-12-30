#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#if defined(AUTO_AIM_WITH_OMNISCOPE)
#include <omniscope/omniscope.hpp>
#else
namespace omniscope
{
template <typename... Args>
inline void log(Args &&...)
{}
}  // namespace omniscope
#endif

#ifndef SP_PROJECT_SOURCE_DIR
#define SP_PROJECT_SOURCE_DIR "."
#endif

namespace tools
{
inline const std::string & project_root()
{
  static const std::string root{SP_PROJECT_SOURCE_DIR};
  return root;
}

/// 展开前导 `~/`（读取 `$HOME`）。非 `~/` 开头原样返回。
inline std::string expand_home(const std::string & path)
{
  if (path.size() >= 2 && path[0] == '~' && path[1] == '/') {
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
      return std::string(home) + path.substr(1);
    }
  } else if (path == "~") {
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
      return std::string(home);
    }
  }
  return path;
}

/// 绝对路径原样返回；`~/` 展开 `$HOME`；若相对路径在当前工作目录下存在则直接返回，否则拼到 CMake PROJECT_SOURCE_DIR。
inline std::string project_path(const std::string & path)
{
  if (path.empty()) return path;
  const std::string expanded = expand_home(path);
  if (expanded.front() == '/') return expanded;
  std::error_code ec;
  if (std::filesystem::exists(expanded, ec)) return expanded;
  std::string rel = expanded;
  if (rel.size() >= 2 && rel[0] == '.' && rel[1] == '/') rel = rel.substr(2);
  return project_root() + "/" + rel;
}

/// 默认单车固定参数文件路径（`~/.config/ckyf_auto_aim/robot.yaml`）。
inline std::string default_robot_config_path()
{
  return expand_home("~/.config/ckyf_auto_aim/robot.yaml");
}

/// 默认单车参数备份目录（`~/.config/ckyf_auto_aim/backups`）。
inline std::string default_robot_backup_dir()
{
  return expand_home("~/.config/ckyf_auto_aim/backups");
}

/// 默认仓库唯一规范模板路径（`configs/robot.template.yaml`）。
inline std::string default_template_path()
{
  return project_path("configs/robot.template.yaml");
}

/// 统一 App 配置路径解析优先级：
/// CLI `--config`/`-c`（或位置参数） > 环境变量 `AUTO_AIM_CONFIG` > `default_path`。
inline std::string resolve_app_config_path(
  int argc, char * argv[], const std::string & default_path)
{
  std::string cli_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help" || arg == "-?") {
      std::fprintf(stderr, "usage: %s [--config <path> | <path>]\n", argv[0]);
      return {};
    }
    if ((arg == "--config" || arg == "-c") && i + 1 < argc) {
      cli_path = argv[++i];
      continue;
    }
    if (arg.rfind("--config=", 0) == 0) {
      cli_path = arg.substr(9);
      continue;
    }
    if (arg.rfind("-c=", 0) == 0) {
      cli_path = arg.substr(3);
      continue;
    }
    if (!arg.empty() && arg.front() != '-') {
      cli_path = arg;
    }
  }
  if (!cli_path.empty()) {
    return expand_home(cli_path);
  }
  const char * env = std::getenv("AUTO_AIM_CONFIG");
  if (env != nullptr && env[0] != '\0') {
    return expand_home(env);
  }
  return expand_home(default_path);
}

/// NX 上把 yaml 里的 .xml / .onnx 换成同名 .engine；其它构建原样返回。
inline std::string sp_model_path(std::string path)
{
#if defined(SP_NX)
  const auto slash = path.find_last_of("/\\");
  const auto dot = path.find_last_of('.');
  if (dot != std::string::npos && (slash == std::string::npos || dot > slash)) {
    path.replace(dot, std::string::npos, ".engine");
  }
#endif
  return path;
}

inline YAML::Node load(const std::string & path)
{
  const auto resolved = project_path(path);
  try {
    return YAML::LoadFile(resolved);
  } catch (const YAML::BadFile & e) {
    omniscope::log(
      "ERROR", "[YAML] Failed to load file: {} ({})", resolved, e.what());
    exit(1);
  } catch (const YAML::ParserException & e) {
    omniscope::log("ERROR", "[YAML] Parser error: {}", e.what());
    exit(1);
  }
}

template <typename T>
inline T read(const YAML::Node & yaml, const std::string & key)
{
  if (yaml[key]) return yaml[key].as<T>();
  omniscope::log("ERROR", "[YAML] {} not found!", key);
  exit(1);
}

/// 读取 YAML 中的路径字段，并解析为相对工程根的绝对路径。
inline std::string read_path(const YAML::Node & yaml, const std::string & key)
{
  return project_path(read<std::string>(yaml, key));
}

}  // namespace tools

#endif  // TOOLS__YAML_HPP
