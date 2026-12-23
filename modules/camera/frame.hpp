#ifndef MODULES_CAMERA_FRAME_HPP
#define MODULES_CAMERA_FRAME_HPP

#include <chrono>
#include <cstdint>
#include <opencv2/core.hpp>

namespace modules
{

struct CamToDet
{
};

/// 图像帧 GSM Topic（由 CameraDevice 写入，ArmorDetector / DebugVizModule 只读按时间戳查询）。
struct ImageFrameTopic
{
};

/// 轻量帧引用：沿控制流 Port 传递，严禁下游重新打戳，必须原样透传 timestamp。
struct FrameRef
{
  uint64_t frame_id = 0;
  std::chrono::steady_clock::time_point timestamp{};
  double camera_fps = 0.0;
};

/// 相机一帧完整图像载荷，存入 `ImageFrameMemory`（GSM）。
struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  uint64_t id = 0;
};

}  // namespace modules

#endif  // MODULES_CAMERA_FRAME_HPP
