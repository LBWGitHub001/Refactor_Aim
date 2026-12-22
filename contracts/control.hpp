#ifndef CONTRACTS_CONTROL_HPP
#define CONTRACTS_CONTROL_HPP

#include <chrono>

#include "tact/core/data/topic.hpp"

namespace contracts
{

using AimCommandTopic = tact::Topic<"AimCommand">;

/// 下行云台控制指令契约（不依赖 Driver 协议头）。
struct AimCommand
{
  std::chrono::steady_clock::time_point timestamp{};
  bool valid = false;
  bool control = false;
  bool fire = false;
  float yaw = 0.0f;
  float pitch = 0.0f;
  float yaw_vel = 0.0f;
  float pitch_vel = 0.0f;
  float yaw_acc = 0.0f;
  float pitch_acc = 0.0f;
};

}  // namespace contracts

#endif  // CONTRACTS_CONTROL_HPP
