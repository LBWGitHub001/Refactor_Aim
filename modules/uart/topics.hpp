#ifndef MODULES_UART_TOPICS_HPP
#define MODULES_UART_TOPICS_HPP

#include <chrono>

#include "Driver/command.hpp"
#include "Driver/serial_bus/protocol.hpp"
#include "tact/core/data/timestamp.hpp"
#include "tact/core/data/topic.hpp"
#include "tact/port/ports.hpp"

namespace modules
{

using GimbalPose = tact::Topic<"GimbalPose">;
using ChassisState = tact::Topic<"ChassisState">;
using RefereeState = tact::Topic<"RefereeState">;
using AimCommand = tact::Topic<"AimCommand">;

/// 输出命令走单独的 Port，接收状态走 GSM。
using CommandOutput = tact::OutPort<io::GimbalCommand, "AimCommand">;

/// 将旧算法的简化命令转换成串口协议字段。
///
/// @param command Methods 层的简化命令，yaw/pitch 为弧度
/// @return 串口协议字段
inline io::GimbalCommand gimbal_command(const io::Command & command)
{
  io::GimbalCommand output{};
  output.control = command.control;
  output.fire = command.shoot;
  output.yaw = static_cast<float>(command.yaw);
  output.pitch = static_cast<float>(command.pitch);
  return output;
}

/// 把 steady_clock 换成 GlobalBus 用的纳秒时间戳。
inline tact::Timestamp to_ts(std::chrono::steady_clock::time_point t)
{
  return tact::Timestamp(
    std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
}

}  // namespace modules

#endif  // MODULES_UART_TOPICS_HPP
