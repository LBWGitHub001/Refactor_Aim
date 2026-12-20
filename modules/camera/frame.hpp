#ifndef MODULES_CAMERA_FRAME_HPP
#define MODULES_CAMERA_FRAME_HPP

#include <chrono>
#include <opencv2/core.hpp>

#include "tact/core/data/topic.hpp"

namespace modules
{

using RawImage = tact::Topic<"RawImage">;

/// 相机一帧。`CameraDevice` 发出，检测模块接收。
struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  int id = 0;
};

}  // namespace modules

#endif  // MODULES_CAMERA_FRAME_HPP
