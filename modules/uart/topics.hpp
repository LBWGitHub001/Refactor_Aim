#ifndef MODULES_UART_TOPICS_HPP
#define MODULES_UART_TOPICS_HPP

#include <chrono>

#include "Driver/serial_bus/protocol.hpp"
#include "tact/core/data/timestamp.hpp"
#include "tact/core/data/topic.hpp"

namespace modules
{

using GimbalPose = tact::Topic<"GimbalPose">;
using ChassisState = tact::Topic<"ChassisState">;
using RefereeState = tact::Topic<"RefereeState">;
using AimCommand = tact::Topic<"AimCommand">;

/// 把 steady_clock 换成 GlobalBus 用的纳秒时间戳。
inline tact::Timestamp to_ts(std::chrono::steady_clock::time_point t)
{
  return tact::Timestamp(
    std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
}

}  // namespace modules

#endif  // MODULES_UART_TOPICS_HPP
