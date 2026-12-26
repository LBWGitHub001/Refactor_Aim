#ifndef MODULES_CAMERA_FRAME_HPP
#define MODULES_CAMERA_FRAME_HPP

#include <chrono>
#include <cstdint>
#include <opencv2/core.hpp>

#include "tact/core/data/topic.hpp"

namespace modules
{

using RawImage = tact::Topic<"RawImage">;
using ImageFrameTopic = tact::Topic<"ImageFrame">;

/// 相机一帧。`CameraDevice` 发出，检测模块接收。
struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  int id = 0;
  double fps = 0.0;
};

/// 轻量图像帧引用，供调试快照关联图像时间戳与帧号。
struct FrameRef
{
  std::uint64_t frame_id = 0;
  std::chrono::steady_clock::time_point timestamp{};
  double camera_fps = 0.0;
};

}  // namespace modules

#endif  // MODULES_CAMERA_FRAME_HPP
