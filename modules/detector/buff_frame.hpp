#pragma once

#include <optional>

#include "methods/detector/buff/buff_type.hpp"
#include "modules/camera/frame.hpp"
#include "tact/core/data/topic.hpp"

namespace modules
{

using BuffObservations = tact::Topic<"BuffObservations">;

/// 保留图像采集时刻。空观测也要通知跟踪器，不能重用上一帧的结果。
struct BuffFrame
{
  ImageFrame image;
  std::optional<auto_buff::PowerRune> rune;
};
}  // namespace modules
