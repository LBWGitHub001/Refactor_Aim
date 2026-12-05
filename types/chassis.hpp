#ifndef TYPES_CHASSIS_HPP
#define TYPES_CHASSIS_HPP

namespace types
{

struct ChassisState
{
  float acc_x = 0;
  float acc_y = 0;
  float acc_z = 0;
};

struct ReferenceState
{
  bool right_down = false;
};

}  // namespace types

#endif  // TYPES_CHASSIS_HPP
