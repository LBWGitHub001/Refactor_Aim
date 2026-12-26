#ifndef METHODS_PIXEL_AUTO_AIM_ROBOT_MODEL_HPP
#define METHODS_PIXEL_AUTO_AIM_ROBOT_MODEL_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <vector>

#include "methods/armor.hpp"
#include "methods/pixel_auto_aim/camera_model.hpp"
#include "methods/pixel_auto_aim/types.hpp"
#include "methods/tracker/track_state.hpp"

namespace pixel_auto_aim
{

/// 单目标纯 2D 像素域 11 维观测 EKF 模型。
/// 状态布局: [0:X, 1:Y, 2:Z, 3:VX, 4:VY, 5:VZ, 6:YAW, 7:W, 8:RF, 9:RL, 10:HL]
class PixelRobotModel
{
public:
  static constexpr int kStateDim = 11;

  enum StateIndex : int
  {
    S_X = 0,
    S_Y = 1,
    S_Z = 2,
    S_VX = 3,
    S_VY = 4,
    S_VZ = 5,
    S_YAW = 6,
    S_W = 7,
    S_RF = 8,
    S_RL = 9,
    S_HL = 10
  };

  PixelRobotModel() = default;
  PixelRobotModel(
    auto_aim::ArmorName name, auto_aim::ArmorType type, auto_aim::ArmorPriority priority,
    const PixelRobotConfig & config);

  void configure(
    auto_aim::ArmorName name, auto_aim::ArmorType type, auto_aim::ArmorPriority priority,
    const PixelRobotConfig & config);

  bool init(const std::vector<PixelArmor2d> & armors, const PixelCameraModel & cam);
  void predict(double dt, const PixelCameraModel & cam);
  bool correct(
    const std::vector<PixelArmor2d> & armors,
    const std::vector<PixelLightbar2d> & extra_lightbars, const PixelCameraModel & cam);

  /// 解析观测雅可比 (4 x 11): [u_upper, v_upper, u_lower, v_lower]^T 对 11 维状态偏导。
  Eigen::Matrix<double, 4, kStateDim> observation_jacobian(
    int bar_id, const PixelCameraModel & cam) const;

  /// 计算指定灯条的上下端点世界坐标。
  std::pair<Eigen::Vector3d, Eigen::Vector3d> lightbar_endpoints_world(int bar_id) const;

  /// 刷新可见性与预测重投影缓存。
  void refresh_observable(const PixelCameraModel & cam);

  /// 导出 15 维只读 TrackState 快照供下游 Planner / DebugViz 复用。
  auto_aim::TrackState to_track_state(std::chrono::steady_clock::time_point timestamp) const;

  bool initialized() const { return initialized_; }
  bool converged() const;
  bool diverged() const;

  auto_aim::ArmorName name() const { return name_; }
  auto_aim::ArmorType armor_type() const { return armor_type_; }
  auto_aim::ArmorPriority priority() const { return priority_; }
  int armor_num() const { return armor_num_; }
  int update_count() const { return update_count_; }

  const Eigen::Matrix<double, kStateDim, 1> & x_vec() const { return x_; }
  const Eigen::Matrix<double, kStateDim, kStateDim> & P_mat() const { return P_; }
  PixelRobotState state() const;
  const PixelTrackedDebug & debug() const { return debug_; }

  /// 测试/诊断辅助：直接设置状态与协方差（不改变 EKF 逻辑）。
  void set_state_for_test(
    const Eigen::Matrix<double, kStateDim, 1> & x,
    const Eigen::Matrix<double, kStateDim, kStateDim> & P, const PixelCameraModel & cam);

private:
  double armor_pitch() const;
  double armor_width() const;
  double radius_for_armor(int armor_idx) const;
  double height_for_armor(int armor_idx) const;
  void clamp_state();
  bool update_lightbar(
    const Eigen::Vector2d & obs_upper, const Eigen::Vector2d & obs_lower, int bar_id,
    const PixelCameraModel & cam);

  auto_aim::ArmorName name_ = auto_aim::ArmorName::not_armor;
  auto_aim::ArmorType armor_type_ = auto_aim::ArmorType::small;
  auto_aim::ArmorPriority priority_ = auto_aim::ArmorPriority::fifth;
  int armor_num_ = 4;
  PixelRobotConfig config_{};

  bool initialized_ = false;
  int update_count_ = 0;

  Eigen::Matrix<double, kStateDim, 1> x_ = Eigen::Matrix<double, kStateDim, 1>::Zero();
  Eigen::Matrix<double, kStateDim, kStateDim> P_ =
    Eigen::Matrix<double, kStateDim, kStateDim>::Identity();

  std::array<bool, 8> visible_{};
  std::array<Eigen::Vector2d, 8> pred_upper_{};
  std::array<Eigen::Vector2d, 8> pred_lower_{};
  PixelTrackedDebug debug_{};
};

}  // namespace pixel_auto_aim

#endif  // METHODS_PIXEL_AUTO_AIM_ROBOT_MODEL_HPP
