#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <filesystem>
#include <string>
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

/// 绝对路径原样返回；若相对路径在当前工作目录下存在则直接返回，否则拼到 CMake PROJECT_SOURCE_DIR。
inline std::string project_path(const std::string & path)
{
  if (path.empty()) return path;
  if (path.front() == '/') return path;
  std::error_code ec;
  if (std::filesystem::exists(path, ec)) return path;
  std::string rel = path;
  if (rel.size() >= 2 && rel[0] == '.' && rel[1] == '/') rel = rel.substr(2);
  return project_root() + "/" + rel;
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
