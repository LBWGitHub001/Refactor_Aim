#ifndef AUTO_AIM_YOLO_DETECT_PARAMS_HPP
#define AUTO_AIM_YOLO_DETECT_PARAMS_HPP

#include <string>

namespace auto_aim
{

/// 检测参数。角度字段由 assemble 从度换成弧度。
struct DetectParams
{
  std::string yolo_name;
  std::string classify_model;
  std::string model_path;
  std::string device;
  double min_confidence = 0;
  bool use_traditional = false;
  bool use_roi = false;
  int roi_x = 0;
  int roi_y = 0;
  int roi_width = 0;
  int roi_height = 0;
  double threshold = 0;
  double max_angle_error = 0;
  double min_lightbar_ratio = 0;
  double max_lightbar_ratio = 0;
  double min_lightbar_length = 0;
  double min_armor_ratio = 0;
  double max_armor_ratio = 0;
  double max_side_ratio = 0;
  double max_rectangular_error = 0;
};

}  // namespace auto_aim

#endif  // AUTO_AIM_YOLO_DETECT_PARAMS_HPP
