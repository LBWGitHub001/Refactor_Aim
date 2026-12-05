#ifndef TYPES_COMMAND_HPP
#define TYPES_COMMAND_HPP

namespace types
{

struct Command
{
  bool control = false;
  bool shoot = false;
  double yaw = 0;
  double pitch = 0;
  double horizon_distance = 0;
};

}  // namespace types

#endif  // TYPES_COMMAND_HPP
