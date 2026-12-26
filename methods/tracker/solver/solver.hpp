#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>

#include "methods/armor.hpp"
#include "methods/params/track_params.hpp"

namespace auto_aim
{
/// 装甲板 PnP 与单帧 4-DOF BA。标定来自 Calibration，姿态由调用方写入云台四元数。
class Solver
{
public:
  /// @param params 相机内参、畸变与云台/相机外参
  explicit Solver(const Calibration & params);

  /// 写回标定矩阵。不改当前云台姿态。
  ///
  /// @param params 内参、畸变与外参
  void apply_params(const Calibration & params);

  /// @return 当前云台到世界系的旋转
  Eigen::Matrix3d R_gimbal2world() const;

  /// @param q IMU 绝对姿态四元数
  void set_R_gimbal2world(const Eigen::Quaterniond & q);

  /// 仅用静态内外参做 IPPE PnP 与多解甄别，写入 `armor.pnp` 与云台系初值。
  ///
  /// @param armor 已填好四个角点、类型和名称的观测
  /// @return 成功解出合法深度候选解时为 true
  bool solve_pnp(Armor & armor) const;

  /// 将 `armor.pnp` 候选解转入世界系并对非平衡板按需跑 4-DOF BA。
  /// 若 `armor.pnp` 尚未解算，会先兜底调用 `solve_pnp`。
  bool refine_pose_ba(Armor & armor) const;

  /// 兼容接口：顺序执行 `solve_pnp` 与 `refine_pose_ba`。
  void solve(Armor & armor) const;

  /// 按世界系位置和偏航角重投影装甲板四角。
  ///
  /// @param xyz_in_world 板心世界坐标，单位 m
  /// @param yaw 世界系偏航角，单位 rad
  /// @param type 大小板，决定物方尺寸
  /// @param name 前哨站用 -15° 俯仰，其余 +15°
  /// @return 图像平面四角
  std::vector<cv::Point2f> reproject_armor(
    const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const;

  /// 用给定俯仰重投影并累加四角像素误差，供前哨站俯仰搜索。
  double oupost_reprojection_error(Armor armor, const double & picth);

  /// 把世界系点投到像素。相机后方的点丢弃。
  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & worldPoints);

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
  Eigen::Matrix3d R_gimbal2imubody_;
  Eigen::Matrix3d R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_gimbal2world_;

  /// 在平面 PnP 的多个候选解中选出物理上合理的一个。
  ///
  /// IPPE 对平面目标恒有两个解，二者重投影误差几乎相同，但 yaw 与距离都可能显著不同。
  /// 选解顺序：深度为正、重投影明显更小、roll 接近 0、仍并列则取 roll 最小者。
  ///
  /// @param rvecs 候选旋转向量，最优解换到下标 0
  /// @param tvecs 候选平移
  /// @param armor 当前观测，用于板型和角点
  /// @return 选出可用解时为 true
  bool select_pnp_solution(
    std::vector<cv::Mat> & rvecs, std::vector<cv::Mat> & tvecs, const Armor & armor) const;

  /// 单帧 4-DOF (t_x, t_y, t_z, yaw) 解析雅可比 LM BA。
  ///
  /// 固定世界系 roll = 0、pitch = ±15°（前哨站 -15°，其余 +15°），
  /// 对 4 个去畸变角点联合优化相机系位置与世界系偏航角。
  ///
  /// @param armor 已写入 `pnp` 候选解及世界系初值的观测，优化成功后覆盖位姿
  void optimize_pose_ba(Armor & armor) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP
