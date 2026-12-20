#include "methods/shooter/shooter.hpp"

#include <yaml-cpp/yaml.h>

#include <omniscope/omniscope.hpp>

#include "tools/math_tools.hpp"

namespace auto_aim
{
Shooter::Shooter(const modules::AimParams & params) : last_command_{false, false, 0, 0}
{
  apply_params(params);
}

void Shooter::apply_params(const modules::AimParams & params)
{
  first_tolerance_ = params.first_tolerance;
  second_tolerance_ = params.second_tolerance;
  judge_distance_ = params.judge_distance;
  auto_fire_ = params.auto_fire;
}

bool Shooter::shoot(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::TrackState> & targets, const Eigen::Vector3d & gimbal_pos)
{
  if (!command.control || targets.empty() || !auto_fire_) return false;

  auto target_x = targets.front().ekf_x()[0];
  auto target_y = targets.front().ekf_x()[3];
  auto tolerance = std::sqrt(tools::square(target_x) + tools::square(target_y)) > judge_distance_
                     ? second_tolerance_
                     : first_tolerance_;
  // omniscope::log("DEBUG", "d(command.yaw) is {:.4f}", std::abs(last_command_.yaw - command.yaw));
  if (
    std::abs(last_command_.yaw - command.yaw) < tolerance * 2 &&  //此时认为command突变不应该射击
    std::abs(gimbal_pos[0] - last_command_.yaw) < tolerance &&    //应该减去上一次command的yaw值
    aimer.debug_aim_point.valid) {
    last_command_ = command;
    return true;
  }

  last_command_ = command;
  return false;
}

}  // namespace auto_aim