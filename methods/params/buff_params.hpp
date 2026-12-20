#ifndef METHODS_PARAMS_BUFF_PARAMS_HPP
#define METHODS_PARAMS_BUFF_PARAMS_HPP

namespace modules
{

/// 能量机关瞄准参数。角度偏置由 assemble 换成弧度。
struct BuffParams
{
  double yaw_offset{};
  double pitch_offset{};
  double fire_gap_time{};
  double predict_time{};
};

}  // namespace modules

#endif  // METHODS_PARAMS_BUFF_PARAMS_HPP
