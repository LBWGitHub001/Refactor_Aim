#ifndef MODULES_MEMORY_SERIAL_SAMPLES_HPP
#define MODULES_MEMORY_SERIAL_SAMPLES_HPP

#include <chrono>
#include <optional>

#include "modules/memory/chassis_state_memory.hpp"
#include "modules/memory/gimbal_state_memory.hpp"
#include "tact/memory/memory.hpp"

namespace modules
{

/// 只读串口采样。每个使用者在 init 中绑定自己的句柄，读取不依赖硬件对象。
struct SerialSamples
{
  tact::GlobalRead<io::GimbalState, "GimbalPose"> gimbal;
  tact::GlobalRead<io::ChassisState, "ChassisState"> chassis;
  tact::GlobalRead<io::ReferenceState, "RefereeState"> reference;

  /// @param t 通常是图像采集时刻
  /// @return 该时刻的插值云台状态；表空则空
  std::optional<io::GimbalState> at(std::chrono::steady_clock::time_point t) const
  {
    auto sample = gimbal.at(to_ts(t));
    if (!sample) return std::nullopt;
    return *sample->get();
  }
};

}  // namespace modules

#endif  // MODULES_MEMORY_SERIAL_SAMPLES_HPP
