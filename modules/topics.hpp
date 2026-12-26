#ifndef MODULES_TOPICS_HPP
#define MODULES_TOPICS_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cstdint>
#include <list>
#include <opencv2/core.hpp>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/armor.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/camera/frame.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/uart/topics.hpp"
#include "tact/core/data/timestamp.hpp"
#include "tact/core/data/topic.hpp"

namespace modules
{

using TrackedTarget = tact::Topic<"TrackedTarget">;
using TrackVizTopic = tact::Topic<"TrackViz">;
using PlanVizTopic = tact::Topic<"PlanViz">;

/// 跟踪输出：最新目标可为空。规划空目标时不下发。
struct TrackFrame
{
  std::optional<auto_aim::TrackState> target;
  std::list<auto_aim::Armor> armors;
};

/// 规划画点。`valid` 为假时不画瞄准点。
struct AimDebug
{
  Eigen::Vector4d xyza{0, 0, 0, 0};
  bool valid = false;
};

/// 跟踪调试快照（写入 `TrackViz` GSM）。
/// 保存 IMU 四元数 `q_imu`，由 `Solver::set_R_gimbal2world(q_imu)` 统一应用外参。
struct TrackVizFrame
{
  FrameRef ref;
  Eigen::Quaterniond q_imu = Eigen::Quaterniond::Identity();
  std::list<auto_aim::Armor> armors;
  std::optional<auto_aim::TrackState> target;
};

/// 规划调试快照（写入 `PlanViz` GSM）。
struct PlanVizFrame
{
  std::chrono::steady_clock::time_point timestamp{};
  double t = 0.0;
  bool has_sample = false;
  bool control = false;
  bool fire = false;
  AimDebug aim_debug;
  Eigen::Vector2d yp_error{0.0, 0.0};
  double fire_thresh = 0.0;

  // Gimbal state snapshot
  float gimbal_yaw = 0.0f;
  float gimbal_yaw_vel = 0.0f;
  float gimbal_pitch = 0.0f;
  float gimbal_pitch_vel = 0.0f;
  std::uint16_t bullet_count = 0;

  // Plan snapshot
  float plan_yaw = 0.0f;
  float plan_yaw_vel = 0.0f;
  float plan_yaw_acc = 0.0f;
  float plan_pitch = 0.0f;
  float plan_pitch_vel = 0.0f;
  float plan_pitch_acc = 0.0f;
  double plan_pitch0 = 0.0;
  double plan_yaw0 = 0.0;
  float plan_target_yaw = 0.0f;
  int k_skip = 1;
  bool is_lock = true;
  bool fire_mpc = false;
  double plan_dist = 0.0;
  double plan_target_age = 0.0;
  double plan_delay_time = 0.0;
  double plan_fly_time = 0.0;
  double plan_hit_dt = 0.0;

  // EKF 8-scalar summary (15-dim layout x[0..7])
  std::array<double, 8> ekf_state{};
  bool has_ekf = false;

  // IMM diagnostics
  bool has_imm = false;
  double mu_cv = 0.0;
  double mu_ca = 0.0;

  // Chassis acceleration
  bool has_chassis = false;
  float acc_x = 0.0f;
  float acc_y = 0.0f;
  float acc_z = 0.0f;

  // Matched armor observation
  bool has_obs = false;
  double obs_yaw = 0.0;
  double obs_pitch = 0.0;
  double obs_dist = 0.0;
  double obs_armor_yaw = 0.0;
};

}  // namespace modules

#endif  // MODULES_TOPICS_HPP
