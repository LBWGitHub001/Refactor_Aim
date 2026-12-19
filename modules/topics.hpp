#ifndef MODULES_TOPICS_HPP
#define MODULES_TOPICS_HPP

#include <chrono>
#include <list>
#include <optional>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "tact/core/data/timestamp.hpp"

#include "modules/camera/frame.hpp"
#include "modules/uart/topics.hpp"
#include "Driver/serial_bus/uart_params.hpp"
#include "Driver/serial_bus/protocol.hpp"
#include "methods/armor.hpp"
#include "methods/params/planner_params.hpp"
#include "methods/tracker/track_state.hpp"
#include "methods/params/track_params.hpp"
#include "modules/detector/frame.hpp"

namespace modules
{

/// 跟踪最新目标 → 规划；规划只当槽读。
struct TrackToPlan
{
};
/// 规划瞄准点 → 跟踪画图；跟踪不当门铃。
struct PlanToDraw
{
};
struct CalibrationTopic
{
};
struct TrackParamsTopic
{
};
struct PlannerParamsTopic
{
};
struct AimParamsTopic
{
};
struct TargetParamsTopic
{
};
struct SentryParamsTopic
{
};
struct BuffParamsTopic
{
};
struct BuffModelTopic
{
};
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
