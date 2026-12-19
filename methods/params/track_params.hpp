#ifndef AUTO_AIM_TRACKER_TRACK_PARAMS_HPP
#define AUTO_AIM_TRACKER_TRACK_PARAMS_HPP

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "methods/armor.hpp"
#include "methods/tracker/track_state.hpp"

namespace auto_aim
{

/// 一种兵种的 EKF 初值。
struct RobotParams
{
  double radius = 0;
  int armor_num = 0;
  std::vector<double> p0;
};

/// 装甲板和能量机关共用的相机标定。
struct Calibration
{
  std::vector<double> R_gimbal2imubody;
  std::vector<double> R_camera2gimbal;
  std::vector<double> t_camera2gimbal;
  std::vector<double> camera_matrix;
  std::vector<double> distort_coeffs;
};

/// 跟踪与 PnP 标定。角度相关量已经是弧度或矩阵，不再打开 YAML。
struct TrackParams : Calibration
{
  int min_detect_count = 0;
  int max_temp_lost_count = 0;
  int outpost_max_temp_lost_count = 0;
  EkfParams ekf;
  RobotParams outpost;
  RobotParams base;
  RobotParams normal;
};

}  // namespace auto_aim

namespace YAML
{

template <>
struct convert<auto_aim::Calibration>
{
  static bool decode(const Node & node, auto_aim::Calibration & out)
  {
    out.R_gimbal2imubody = node["R_gimbal2imubody"].as<std::vector<double>>();
    out.R_camera2gimbal = node["R_camera2gimbal"].as<std::vector<double>>();
    out.t_camera2gimbal = node["t_camera2gimbal"].as<std::vector<double>>();
    out.camera_matrix = node["camera_matrix"].as<std::vector<double>>();
    out.distort_coeffs = node["distort_coeffs"].as<std::vector<double>>();
    if (
      out.R_gimbal2imubody.size() != 9 || out.R_camera2gimbal.size() != 9 ||
      out.t_camera2gimbal.size() != 3 || out.camera_matrix.size() != 9 ||
      out.distort_coeffs.size() < 5) {
      throw std::runtime_error("跟踪标定向量长度不对");
    }
    return true;
  }
};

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
    out.min_detect_count = node["min_detect_count"].as<int>();
    out.max_temp_lost_count = node["max_temp_lost_count"].as<int>();
    out.outpost_max_temp_lost_count = node["outpost_max_temp_lost_count"].as<int>();
    const Node ekf = node["ekf"];
    out.ekf.q_xyz_acc_var = ekf["q_xyz_acc_var"].as<double>();
    out.ekf.q_yaw_acc_var = ekf["q_yaw_acc_var"].as<double>();
    out.ekf.r_yaw = ekf["r_yaw"].as<double>();
    out.ekf.r_pitch = ekf["r_pitch"].as<double>();
    out.ekf.r_dist_base = ekf["r_dist_base"].as<double>();
    out.ekf.r_dist_k = ekf["r_dist_k"].as<double>(-1.0);
    out.ekf.r_yaw_adaptive_factor = ekf["r_yaw_adaptive_factor"].as<double>(50.0);
    out.ekf.m_ax = ekf["m_ax"].as<double>(10.0);
    out.ekf.m_ay = ekf["m_ay"].as<double>(10.0);
    out.ekf.enable_ego_acc = ekf["enable_ego_acc"].as<bool>(false) && std::isfinite(out.ekf.m_ax) &&
                             std::isfinite(out.ekf.m_ay) && out.ekf.m_ax >= 0 && out.ekf.m_ay >= 0;
    if (ekf["outpost_jump"] && ekf["outpost_jump"].IsDefined()) {
      const Node jump = ekf["outpost_jump"];
      out.ekf.outpost_anchor_enabled = jump["enabled"].as<bool>(true);
      out.ekf.outpost_anchor_min_count = jump["anchor_min_count"].as<int>(5);
      out.ekf.outpost_anchor_sigma_gate = jump["anchor_sigma_gate"].as<double>(3.0);
    }
    out.outpost = decode_robot(ekf["outpost"]);
    out.base = decode_robot(ekf["base"]);
    out.normal = decode_robot(ekf["normal"]);
    static_cast<auto_aim::Calibration &>(out) = node.as<auto_aim::Calibration>();
    return true;
  }
};

}  // namespace YAML

#endif  // AUTO_AIM_TRACKER_TRACK_PARAMS_HPP
