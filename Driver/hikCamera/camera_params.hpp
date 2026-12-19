#ifndef IO_CAMERA_CAMERA_PARAMS_HPP
#define IO_CAMERA_CAMERA_PARAMS_HPP

#include <string>

namespace io
{

/// 海康相机的曝光、增益和设备标识。
struct CameraParams
{
  std::string camera_name;
  double exposure_ms = 0;
  double gain = 0;
  std::string vid_pid;
};

}  // namespace io

#endif  // IO_CAMERA_CAMERA_PARAMS_HPP
