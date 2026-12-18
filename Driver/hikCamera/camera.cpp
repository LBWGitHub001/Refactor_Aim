#include "camera.hpp"

#include <stdexcept>

#include "hikrobot/hikrobot.hpp"

namespace io
{

Camera::Camera(const CameraParams & params)
{
  if (params.camera_name == "hikCamera" || params.camera_name == "hikrobot") {
    camera_ = std::make_unique<HikRobot>(params.exposure_ms, params.gain, params.vid_pid);
    return;
  }
  throw std::runtime_error("Unknown camera_name: " + params.camera_name + "!");
}

void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  camera_->read(img, timestamp);
  cam_meter_.tick();
}

}  // namespace io
