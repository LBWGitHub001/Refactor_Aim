#pragma once

#include <list>
#include <optional>

#include "methods/armor.hpp"
#include "methods/tracker/track_state.hpp"

namespace modules
{
/// 目标与观测一起跨线程发布，规划线程始终持有同一帧的快照。
struct TrackingSample
{
  std::optional<auto_aim::TrackState> target;
  std::list<auto_aim::Armor> armors;
};
struct TrackingOutput
{
};
struct ProjectionOutput
{
};
}  // namespace modules
