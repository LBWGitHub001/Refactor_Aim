#ifndef MODULES_FRAME_PIPELINE_HPP
#define MODULES_FRAME_PIPELINE_HPP

#include <optional>
#include <memory>
#include <string>
#include <utility>

#include "modules/tact.hpp"
#include "modules/detector/frame.hpp"
#include "tools/yaml.hpp"
#include "modules/uart/topics.hpp"
#include "Driver/command.hpp"

#include "modules/topics.hpp"

namespace modules
{

/// 只读串口采样（非姿态标量字段与最新状态）。姿态插值已迁入 `tact::tf`。
struct SerialSamples
{
  tact::GlobalBus<io::GimbalState, GimbalStateTopic>::ReadOnly gimbal;
  tact::GlobalBus<io::ChassisState, ChassisStateTopic>::ReadOnly chassis;
  tact::GlobalBus<io::ReferenceState, ReferenceStateTopic>::ReadOnly reference;

  std::optional<io::GimbalState> latest_gimbal() const
  {
    const auto handle = gimbal.latest_handle();
    if (!handle) return std::nullopt;
    return **handle;
  }

  std::optional<io::ChassisState> latest_chassis() const
  {
    const auto handle = chassis.latest_handle();
    if (!handle) return std::nullopt;
    return **handle;
  }

  std::optional<io::GimbalState> at(std::chrono::steady_clock::time_point t) const
  {
    auto sample = gimbal.at(to_ts(t));
    if (sample) return *sample->get();
    return latest_gimbal();
  }
};

/// 输出命令走单独的 Port，接收状态走 GSM。
using CommandOutput = tact::OutPort<io::GimbalCommand, PlanToUart>;

/// 将旧算法的简化命令转换成串口协议字段。
inline io::GimbalCommand gimbal_command(const io::Command & command)
{
  io::GimbalCommand output{};
  output.control = command.control;
  output.fire = command.shoot;
  output.yaw = static_cast<float>(command.yaw);
  output.pitch = static_cast<float>(command.pitch);
  return output;
}

}  // namespace modules

#endif  // MODULES_FRAME_PIPELINE_HPP
