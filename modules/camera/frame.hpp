#ifndef MODULES_CAMERA_FRAME_HPP
#define MODULES_CAMERA_FRAME_HPP

#include <chrono>

#include <opencv2/core.hpp>

#include "Driver/hikCamera/camera_params.hpp"

namespace modules
{

/// 相机的图像流和初始化参数分别使用不同的 Topic。
struct CamToDet {};
struct CameraParamsTopic {};

/// 相机一帧。`CameraDevice` 发出，`DetectorModule` 接收。
struct ImageFrame
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp{};
  int id = 0;
};

}  // namespace modules

#endif  // MODULES_CAMERA_FRAME_HPP
