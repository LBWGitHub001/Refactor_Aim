#ifndef METHODS_PIXEL_AUTO_AIM_TYPES_HPP
#define METHODS_PIXEL_AUTO_AIM_TYPES_HPP

#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#include "methods/armor.hpp"

namespace pixel_auto_aim
{

// 物理尺寸与俯仰约定（与仓库 Solver 严格一致）
inline constexpr double kLightbarLength = 0.056;       // m
inline constexpr double kBigArmorWidth = 0.230;        // m
inline constexpr double kSmallArmorWidth = 0.135;      // m
inline constexpr double kNormalArmorPitchRad = 15.0 * M_PI / 180.0;
inline constexpr double kOutpostArmorPitchRad = -15.0 * M_PI / 180.0;

/// 纯 2D 像素域单根灯条观测（保留原图与去畸变理想针孔坐标）
struct PixelLightbar2d
{
  auto_aim::Color color = auto_aim::Color::extinguish;
  auto_aim::ArmorName name = auto_aim::ArmorName::not_armor;
  auto_aim::ArmorType armor_type = auto_aim::ArmorType::small;
  Eigen::Vector2d upper_raw = Eigen::Vector2d::Zero();
  Eigen::Vector2d lower_raw = Eigen::Vector2d::Zero();
  Eigen::Vector2d upper = Eigen::Vector2d::Zero();
  Eigen::Vector2d lower = Eigen::Vector2d::Zero();
};

/// 纯 2D 像素域装甲板观测（四角点顺序 tl, tr, br, bl 与 Armor::points 同序）
struct PixelArmor2d
{
  auto_aim::Color color = auto_aim::Color::extinguish;
  auto_aim::ArmorName name = auto_aim::ArmorName::not_armor;
  auto_aim::ArmorType type = auto_aim::ArmorType::small;
  auto_aim::ArmorPriority priority = auto_aim::ArmorPriority::fifth;
  double confidence = 0.0;
  std::array<Eigen::Vector2d, 4> raw_points{};
  std::array<Eigen::Vector2d, 4> undist_points{};
};

/// 前端像素预处理配置
struct PixelFrontendConfig
{
  double image_margin = 20.0;
  bool enable_green_light_filter = false;
  int green_threshold = 120;
  double green_min_area = 20.0;
};

/// 单目标 11 维纯 2D 像素域 EKF 配置
struct PixelRobotConfig
{
  // 几何上下界
  double radius_forward_min = 0.12;
  double radius_forward_max = 0.45;
  double radius_lateral_min = 0.12;
  double radius_lateral_max = 0.45;
  double height_lateral_min = -0.25;
  double height_lateral_max = 0.25;

  // 初始半径
  double default_radius = 0.20;
  double outpost_radius = 0.2765;
  double base_radius = 0.3205;

  // 可见性门限
  double yaw_full_max_rad = 70.0 * M_PI / 180.0;
  double yaw_part_max_rad = 88.0 * M_PI / 180.0;

  // 连续时间过程噪声谱密度（随 dt 积分离散化）
  double q_acc_xy = 12.0;    // (m/s^2)^2
  double q_acc_z = 2.0;      // (m/s^2)^2
  double q_acc_yaw = 40.0;   // (rad/s^2)^2
  double q_geom_r = 1e-4;    // m^2/s
  double q_geom_h = 1e-4;    // m^2/s

  // 像素观测噪声与鲁棒门控
  double pixel_obs_var = 16.0;             // px^2
  double nis_gate = 25.0;                  // 4 DOF chi-square gate
  double huber_k = 3.0;                    // normalized residual Huber threshold
  double max_anchor_corner_err_px = 120.0; // anchor mean corner error gate
  int min_converge_updates = 6;
  double max_converge_cov_xy = 1.0;
};

/// 多目标管理器配置
struct PixelTrackerConfig
{
  PixelRobotConfig robot;
  double timeout_seconds = 0.6;
  double max_dt_seconds = 0.15;
  auto_aim::Color enemy_color = auto_aim::Color::blue;
};

/// 11 维纯 2D 像素域 EKF 导出状态结构
struct PixelRobotState
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double yaw = 0.0;
  double omega = 0.0;
  double radius_forward = 0.20;
  double radius_lateral = 0.20;
  double height_lateral = 0.0;
};

/// 调试重投影信息
struct PixelTrackedDebug
{
  std::vector<std::array<Eigen::Vector2d, 4>> predicted_armors_2d;
  std::vector<std::pair<int, Eigen::Vector2d>> tracked_lightbars;
  double last_max_nis = 0.0;
  int rejected_lightbars = 0;
};

}  // namespace pixel_auto_aim

#endif  // METHODS_PIXEL_AUTO_AIM_TYPES_HPP
