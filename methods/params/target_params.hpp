#ifndef METHODS_PARAMS_TARGET_PARAMS_HPP
#define METHODS_PARAMS_TARGET_PARAMS_HPP

#include "methods/armor.hpp"

namespace modules
{

/// 选板颜色。
struct TargetParams
{
  auto_aim::Color enemy = auto_aim::Color::blue;
};

}  // namespace modules

#endif  // METHODS_PARAMS_TARGET_PARAMS_HPP
