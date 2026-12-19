#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include <memory>

#include <opencv2/opencv.hpp>

#include "camera_params.hpp"
#include "fps_meter.hpp"

namespace io
{

class CameraBase
{
 public:
  virtual ~CameraBase() = default;
  /// 停机时唤醒阻塞的单个读线程。
  virtual void cancel_read() = 0;
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
};

class Camera
{
 public:
  explicit Camera(const CameraParams & params);
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  /// 仅在停机时调用，调用方应丢弃被唤醒的读操作返回的帧。
  void cancel_read() { camera_->cancel_read(); }
  double fps() const { return cam_meter_.fps(); }

 private:
  std::unique_ptr<CameraBase> camera_;
  FpsMeter cam_meter_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP
