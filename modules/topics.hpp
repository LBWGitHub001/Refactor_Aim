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

/// 规划调试快照（写入 `PlanViz` GSM），仅供 `DebugVizModule` 叠加 2D 预测瞄准红框。
struct PlanVizFrame
{
  std::chrono::steady_clock::time_point timestamp{};
  bool has_sample = false;
  bool control = false;
  AimDebug aim_debug;
};

}  // namespace modules

#endif  // MODULES_TOPICS_HPP
