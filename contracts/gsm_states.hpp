#ifndef CONTRACTS_GSM_STATES_HPP
#define CONTRACTS_GSM_STATES_HPP

#include <chrono>
#include <cstdint>

#include "tact/core/data/timestamp.hpp"
#include "tact/core/data/topic.hpp"

namespace contracts
{

using GimbalPoseTopic = tact::Topic<"GimbalPose">;
using ChassisStateTopic = tact::Topic<"ChassisState">;
using RefereeStateTopic = tact::Topic<"RefereeState">;

/// 将 steady_clock 转换为 GlobalBus 纳秒时间戳。
inline tact::Timestamp to_timestamp(std::chrono::steady_clock::time_point t)
{
  return tact::Timestamp(
    std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
}

/// 云台姿态与模式（由串口接收设备写入 GSM）。
struct GimbalState
{
  std::chrono::steady_clock::time_point timestamp{};
  double q[4]{1.0, 0.0, 0.0, 0.0};
  std::uint8_t mode = 0;
  bool valid = false;
};

/// 底盘加速度与运动状态（可选 GSM，未挂载或超时时 valid == false）。
struct ChassisState
{
  std::chrono::steady_clock::time_point timestamp{};
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  double ax = 0.0;
  double ay = 0.0;
  bool valid = false;
};

/// 裁判系统与操作手状态（可选 GSM，未挂载或超时时 valid == false）。
struct RefereeState
{
  std::chrono::steady_clock::time_point timestamp{};
  std::uint8_t enemy_color = 0;
  double bullet_speed = 0.0;
  std::uint16_t bullet_count = 0;
  bool valid = false;
};

}  // namespace contracts

#endif  // CONTRACTS_GSM_STATES_HPP
