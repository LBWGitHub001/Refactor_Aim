#ifndef AUTO_AIM_YOLO_DETECT_PARAMS_HPP
#define AUTO_AIM_YOLO_DETECT_PARAMS_HPP

#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include "tools/yaml.hpp"

namespace auto_aim
{

/// 检测参数。角度字段在 YAML 转换时已经换成弧度。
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

namespace YAML
{

template <>
struct convert<auto_aim::DetectParams>
{
  static bool decode(const Node & node, auto_aim::DetectParams & out)
  {
    if (!node.IsMap()) {
      return false;
    }
    out.yolo_name = node["yolo_name"].as<std::string>();
    out.device = node["device"].as<std::string>();
    if (out.yolo_name != "none") {
      out.classify_model = tools::project_path(node["classify_model"].as<std::string>());
      const std::string key = out.yolo_name + "_model_path";
      if (!node[key]) {
        throw std::runtime_error("缺少模型路径: " + key);
      }
      out.model_path = tools::sp_model_path(tools::project_path(node[key].as<std::string>()));
    }
    out.min_confidence = node["min_confidence"].as<double>();
    out.use_traditional = node["use_traditional"].as<bool>();
    out.use_roi = node["use_roi"].as<bool>();
    out.roi_x = node["roi"]["x"].as<int>();
    out.roi_y = node["roi"]["y"].as<int>();
    out.roi_width = node["roi"]["width"].as<int>();
    out.roi_height = node["roi"]["height"].as<int>();
    out.threshold = node["threshold"].as<double>();
    out.max_angle_error = node["max_angle_error"].as<double>() / 57.3;
    out.min_lightbar_ratio = node["min_lightbar_ratio"].as<double>();
    out.max_lightbar_ratio = node["max_lightbar_ratio"].as<double>();
    out.min_lightbar_length = node["min_lightbar_length"].as<double>();
    out.min_armor_ratio = node["min_armor_ratio"].as<double>();
    out.max_armor_ratio = node["max_armor_ratio"].as<double>();
    out.max_side_ratio = node["max_side_ratio"].as<double>();
    out.max_rectangular_error = node["max_rectangular_error"].as<double>() / 57.3;
    return true;
  }
};

}  // namespace YAML

#endif  // AUTO_AIM_YOLO_DETECT_PARAMS_HPP
