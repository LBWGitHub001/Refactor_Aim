#pragma once

#include <string>
#include <yaml-cpp/yaml.h>

#include "tools/yaml.hpp"

namespace modules
{
struct BuffModelTopic
{
};
struct BuffModelParams
{
  std::string path;
};
}  // namespace modules

namespace YAML
{
template <>
struct convert<modules::BuffModelParams>
{
  static bool decode(const Node & node, modules::BuffModelParams & out)
  {
    out.path = tools::sp_model_path(tools::project_path(node.as<std::string>()));
    return true;
  }
};

}  // namespace YAML
