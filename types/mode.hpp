#ifndef TYPES_MODE_HPP
#define TYPES_MODE_HPP

#include <string>
#include <vector>

namespace types
{

enum Mode
{
  idle,
  auto_aim,
  small_buff,
  big_buff,
  outpost
};

inline const std::vector<std::string> MODES = {
  "idle", "auto_aim", "small_buff", "big_buff", "outpost"};

enum ShootMode
{
  left_shoot,
  right_shoot,
  both_shoot
};

inline const std::vector<std::string> SHOOT_MODES = {"left_shoot", "right_shoot", "both_shoot"};

}  // namespace types

#endif  // TYPES_MODE_HPP
