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
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
};

class Camera
{
 public:
  explicit Camera(const CameraParams & params);
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  double fps() const { return cam_meter_.fps(); }

 private:
  std::unique_ptr<CameraBase> camera_;
  FpsMeter cam_meter_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP
