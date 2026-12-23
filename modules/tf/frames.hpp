#ifndef MODULES_TF_FRAMES_HPP
#define MODULES_TF_FRAMES_HPP

#include "tact/tf/tf.hpp"

namespace modules
{

/// 编译期坐标系标签（方案 A：3 跳物理链，UartModule 零外参依赖）：
/// World --Static(R_g2i^T)--> ImuAbs --Dynamic(1024, q_imu)--> ImuBody
///       --Static(R_g2i)--> Gimbal --Static(R_c2g, t_c2g)--> Camera
struct WorldFrame
{
};
struct ImuAbsFrame
{
};
struct ImuBodyFrame
{
};
struct GimbalFrame
{
};
struct CameraFrame
{
};

using EdgeWorldImuAbs = tact::tf::StaticEdge<WorldFrame, ImuAbsFrame>;
using EdgeImuAbsImuBody = tact::tf::DynamicEdge<ImuAbsFrame, ImuBodyFrame, 1024>;
using EdgeImuBodyGimbal = tact::tf::StaticEdge<ImuBodyFrame, GimbalFrame>;
using EdgeGimbalCamera = tact::tf::StaticEdge<GimbalFrame, CameraFrame>;

using AutoAimTfGraph =
  tact::tf::TfGraph<EdgeWorldImuAbs, EdgeImuAbsImuBody, EdgeImuBodyGimbal, EdgeGimbalCamera>;

}  // namespace modules

#endif  // MODULES_TF_FRAMES_HPP
