#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>

#include "Driver/command.hpp"
#include "methods/params/aim_params.hpp"
#include "methods/tracker/track_state.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid;
  Eigen::Vector4d xyza;
};

class Aimer
{
public:
  AimPoint debug_aim_point;
  explicit Aimer(const modules::AimParams & params);

  /// 写回偏置、切换角和延迟。
  ///
  /// @param params 按名组装后的瞄准参数
  void apply_params(const modules::AimParams & params);
  io::Command aim(
    std::list<TrackState> targets, std::chrono::steady_clock::time_point timestamp,
    double bullet_speed, bool to_now = true);

  io::Command aim(
    std::list<TrackState> targets, std::chrono::steady_clock::time_point timestamp,
    double bullet_speed, io::ShootMode shoot_mode, bool to_now = true);

private:
  double yaw_offset_;
  std::optional<double> left_yaw_offset_, right_yaw_offset_;
  double pitch_offset_;
  double comming_angle_;
  double leaving_angle_;
  double lock_id_ = -1;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  AimPoint choose_aim_point(const TrackState & target);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP