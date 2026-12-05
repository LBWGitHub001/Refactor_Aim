#ifndef IO_GIMBAL_GIMBAL_LINK_HPP
#define IO_GIMBAL_GIMBAL_LINK_HPP

#include <chrono>

#include <Eigen/Geometry>

#include "modules/uart/protocol.hpp"

namespace io
{

/// 发给云台的 8 个数。单位是弧度和弧度每秒；加速度字段协议里没有，发送时忽略。
struct GimbalCommand
{
  bool control = false;
  bool fire = false;
  float yaw = 0;
  float yaw_vel = 0;
  float yaw_acc = 0;
  float pitch = 0;
  float pitch_vel = 0;
  float pitch_acc = 0;
};

/// 跟踪按图像时刻取姿态。命令走 `PlanToUart` 端口，不经过这里。
class GimbalLink
{
 public:
  virtual ~GimbalLink() = default;

  /// 按图像时刻做四元数插值。
  /// @param t 这一帧相机给出的时间
  virtual Eigen::Quaterniond q(std::chrono::steady_clock::time_point t) = 0;
};

}  // namespace io

#endif  // IO_GIMBAL_GIMBAL_LINK_HPP
