#pragma once

#include <chrono>
#include "Driver/serial_bus/protocol.hpp"
#include "Driver/serial_bus/uart_params.hpp"
#include "tact/core/data/timestamp.hpp"

namespace modules
{
struct PlanToUart
{
};
struct UartParamsTopic
{
};
struct GimbalStateTopic
{
};
struct ChassisStateTopic
{
};
struct ReferenceStateTopic
{
};

/// 把 steady_clock 换成 GlobalBus 用的纳秒时间戳。
inline tact::Timestamp to_ts(std::chrono::steady_clock::time_point t)
{
  return tact::Timestamp(
    std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
}

}  // namespace modules
