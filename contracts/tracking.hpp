#ifndef CONTRACTS_TRACKING_HPP
#define CONTRACTS_TRACKING_HPP

#include <Eigen/Dense>
#include <optional>
#include <vector>

#include "methods/armor.hpp"
#include "methods/tracker/track_state.hpp"
#include "tact/core/data/topic.hpp"

namespace contracts
{

using TrackedTarget = tact::Topic<"TrackedTarget">;
using AimDebugTopic = tact::Topic<"AimDebug">;

/// 跟踪输出契约：禁用 std::list，改用连续容器 std::vector。
struct TrackFrame
{
  std::optional<auto_aim::TrackState> target;
  std::vector<auto_aim::Armor> armors;
};

/// 规划调试画点契约。
struct AimDebug
{
  Eigen::Vector4d xyza{0, 0, 0, 0};
  bool valid = false;
};

}  // namespace contracts

#endif  // CONTRACTS_TRACKING_HPP
