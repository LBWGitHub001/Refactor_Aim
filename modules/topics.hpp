#ifndef MODULES_TOPICS_HPP
#define MODULES_TOPICS_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <list>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/armor.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/camera/frame.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/uart/topics.hpp"
#include "tact/core/data/timestamp.hpp"

namespace modules
{

/// 跟踪最新目标 → 规划；规划只当槽读。
struct TrackToPlan
{
};

/// 跟踪调试快照 GSM Topic（ArmorTracker 写，DebugVizModule 读）。
struct TrackVizTopic
{
};

/// 规划调试快照 GSM Topic（PlannerModule 写，DebugVizModule 读）。
struct PlanVizTopic
{
};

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

/// 跟踪调试快照（写入 TrackVizTopic GSM）。
struct TrackVizFrame
{
  FrameRef ref;
  Eigen::Matrix3d R_gimbal2world = Eigen::Matrix3d::Identity();
  std::list<auto_aim::Armor> armors;
  std::optional<auto_aim::TrackState> target;
};

/// 规划调试快照（写入 PlanVizTopic GSM）。
struct PlanVizFrame
{
  std::chrono::steady_clock::time_point timestamp{};
  bool control = false;
  bool fire = false;
  AimDebug aim_debug;
  Eigen::Vector2d yp_error{0.0, 0.0};
  std::array<double, 8> ekf_state{};
  bool has_ekf = false;
};

}  // namespace modules

#endif  // MODULES_TOPICS_HPP
