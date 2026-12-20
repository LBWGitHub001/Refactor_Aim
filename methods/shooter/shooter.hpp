#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <string>

#include "Driver/command.hpp"
#include "methods/params/aim_params.hpp"
#include "methods/planner/aimer.hpp"

namespace auto_aim
{
class Shooter
{
public:
  Shooter(const modules::AimParams & params);

  /// 写回射击容差和自动开火开关。
  ///
  /// @param params 按名组装后的瞄准参数
  void apply_params(const modules::AimParams & params);

  bool shoot(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const std::list<auto_aim::TrackState> & targets, const Eigen::Vector3d & gimbal_pos);

private:
  io::Command last_command_;
  double judge_distance_;
  double first_tolerance_;
  double second_tolerance_;
  bool auto_fire_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP