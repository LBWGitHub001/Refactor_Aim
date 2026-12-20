#ifndef MODULES_FRAME_PIPELINE_HPP
#define MODULES_FRAME_PIPELINE_HPP

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "Driver/command.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/chassis_state_memory.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "modules/uart/topics.hpp"
#include "tools/yaml.hpp"

namespace modules
{

/// 只读串口采样。每个使用者在 init 中绑定自己的句柄，读取不依赖硬件对象。
struct SerialSamples
{
  tact::GlobalBus<io::GimbalState, GimbalPose>::ReadOnly gimbal;
  tact::GlobalBus<io::ChassisState, ChassisState>::ReadOnly chassis;
  tact::GlobalBus<io::ReferenceState, RefereeState>::ReadOnly reference;

  std::optional<io::GimbalState> at(std::chrono::steady_clock::time_point t) const
  {
    auto sample = gimbal.at(to_ts(t));
    if (!sample) return std::nullopt;
    return *sample->get();
  }
};

/// 输出命令走单独的 Port，接收状态走 GSM。
using CommandOutput = tact::OutPort<io::GimbalCommand, AimCommand>;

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
