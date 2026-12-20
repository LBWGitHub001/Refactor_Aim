#ifndef MODULES_TOPICS_HPP
#define MODULES_TOPICS_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <opencv2/core.hpp>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/armor.hpp"
#include "methods/tracker/track_state.hpp"
#include "modules/camera/frame.hpp"
#include "modules/detector/frame.hpp"
#include "modules/uart/topics.hpp"
#include "tact/core/data/timestamp.hpp"
#include "tact/core/data/topic.hpp"

namespace modules
{

using TrackedTarget = tact::Topic<"TrackedTarget">;
using AimDebugTopic = tact::Topic<"AimDebug">;

/// 跟踪输出：最新目标可为空。规划空目标时不下发。
struct TrackFrame
{
  std::optional<auto_aim::TrackState> target;
  std::list<auto_aim::Armor> armors;
};

/// 规划画点。`valid` 为假时跟踪不画瞄准点。
struct AimDebug
{
  Eigen::Vector4d xyza{0, 0, 0, 0};
  bool valid = false;
};

}  // namespace modules

#endif  // MODULES_TOPICS_HPP
