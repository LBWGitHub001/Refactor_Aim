#ifndef AUTO_AIM_TRACKER_TRACK_PARAMS_HPP
#define AUTO_AIM_TRACKER_TRACK_PARAMS_HPP

#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{

/// 一种兵种的 EKF 初值。
struct RobotParams
{
  double radius = 0;
  int armor_num = 0;
  std::vector<double> p0;
};

/// 跟踪与 PnP 标定。角度相关量已经是弧度或矩阵，不再打开 YAML。
struct TrackParams
{
  Color enemy_color = Color::blue;
  int min_detect_count = 0;
  int max_temp_lost_count = 0;
  int outpost_max_temp_lost_count = 0;
  EkfParams ekf;
  RobotParams outpost;
  RobotParams base;
  RobotParams normal;
  std::vector<double> R_gimbal2imubody;
  std::vector<double> R_camera2gimbal;
  std::vector<double> t_camera2gimbal;
  std::vector<double> camera_matrix;
  std::vector<double> distort_coeffs;
};

}  // namespace auto_aim

namespace YAML
{

template <>
struct convert<auto_aim::TrackParams>
{
  static auto_aim::RobotParams decode_robot(const Node & node)
  {
    auto_aim::RobotParams out;
    out.radius = node["radius"].as<double>();
    out.armor_num = node["armor_num"].as<int>();
    out.p0 = node["p0"].as<std::vector<double>>();
    return out;
  }

  static bool decode(const Node & node, auto_aim::TrackParams & out)
  {
    if (!node.IsMap()) {
      return false;
    }
    const std::string color = node["enemy_color"].as<std::string>();
    out.enemy_color = (color == "red") ? auto_aim::Color::red : auto_aim::Color::blue;
    out.min_detect_count = node["min_detect_count"].as<int>();
    out.max_temp_lost_count = node["max_temp_lost_count"].as<int>();
    out.outpost_max_temp_lost_count = node["outpost_max_temp_lost_count"].as<int>();
    const Node ekf = node["ekf"];
    out.ekf.q_xyz_acc_var = ekf["q_xyz_acc_var"].as<double>();
    out.ekf.q_yaw_acc_var = ekf["q_yaw_acc_var"].as<double>();
    out.ekf.r_yaw = ekf["r_yaw"].as<double>();
    out.ekf.r_pitch = ekf["r_pitch"].as<double>();
    out.ekf.r_dist_base = ekf["r_dist_base"].as<double>();
    out.outpost = decode_robot(ekf["outpost"]);
    out.base = decode_robot(ekf["base"]);
    out.normal = decode_robot(ekf["normal"]);
    out.R_gimbal2imubody = node["R_gimbal2imubody"].as<std::vector<double>>();
    out.R_camera2gimbal = node["R_camera2gimbal"].as<std::vector<double>>();
    out.t_camera2gimbal = node["t_camera2gimbal"].as<std::vector<double>>();
    out.camera_matrix = node["camera_matrix"].as<std::vector<double>>();
    out.distort_coeffs = node["distort_coeffs"].as<std::vector<double>>();
    if (out.R_gimbal2imubody.size() != 9 || out.R_camera2gimbal.size() != 9 ||
        out.t_camera2gimbal.size() != 3 || out.camera_matrix.size() != 9 ||
        out.distort_coeffs.size() < 5) {
      throw std::runtime_error("跟踪标定向量长度不对");
    }
    return true;
  }
};

}  // namespace YAML

#endif  // AUTO_AIM_TRACKER_TRACK_PARAMS_HPP
