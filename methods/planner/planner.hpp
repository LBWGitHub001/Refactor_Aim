#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <list>
#include <optional>

#include "methods/params/planner_params.hpp"
#include "methods/tracker/track_state.hpp"
#include "third_party/tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

struct Plan
{
  bool control;
  bool fire;
  float target_yaw;
  float target_pitch;
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  double yaw0;    // 新增：MPC 解算前的理想瞄准 yaw
  double pitch0;  // 新增：MPC 解算前的理想发射 pitch
};

class Planner
{
public:
  Eigen::Vector4d debug_xyza;
  explicit Planner(const PlannerParams & params);

  /// 把新的标量写回已有求解器。Q/R/加速度约束在构造时已经装进 TinyMPC，这里不重建。
  ///
  /// @param params 按名组装后的规划参数
  void apply_params(const PlannerParams & params);

  Plan plan(TrackState target, double bullet_speed);
  Plan plan(std::optional<TrackState> target, double bullet_speed);

  double fire_thresh() const { return fire_thresh_; }

private:
  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;

  TinySolver * yaw_solver_;
  TinySolver * pitch_solver_;

  void setup_yaw_solver(const PlannerParams & params);
  void setup_pitch_solver(const PlannerParams & params);

  Eigen::Matrix<double, 2, 1> aim(const TrackState & target, double bullet_speed);
  Trajectory get_trajectory(TrackState & target, double yaw0, double bullet_speed);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP