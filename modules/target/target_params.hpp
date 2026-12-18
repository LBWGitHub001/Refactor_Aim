#pragma once

#include <yaml-cpp/yaml.h>

#include "modules/armor.hpp"

namespace modules
{
struct TargetParamsTopic
{
};
struct TargetParams
{
  auto_aim::Color enemy = auto_aim::Color::blue;
};
}  // namespace modules

namespace YAML
{
template <>
struct convert<modules::TargetParams>
{
  static bool decode(const Node & node, modules::TargetParams & params)
  {
    params.enemy = node["enemy_color"].as<std::string>() == "red" ? auto_aim::red : auto_aim::blue;
    return true;
  }
};
}  // namespace YAML
