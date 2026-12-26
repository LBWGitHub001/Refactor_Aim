#ifndef AUTO_AIM__TARGET_UPDATER_HPP
#define AUTO_AIM__TARGET_UPDATER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <optional>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/armor.hpp"
#include "methods/params/track_params.hpp"
#include "methods/tracker/solver/solver.hpp"
#include "methods/tracker/track_state.hpp"

namespace auto_aim
{

/// 无状态机、纯具体步骤的目标建轨与更新器：
/// 只负责按需 BA 精修、选型初始化 `TrackState`、预测与主/兜底关联更新及错分类纠偏。
class TargetUpdater
{
public:
  TargetUpdater(const TrackParams & params, Solver & solver);

  void apply_params(const TrackParams & params);

  void clear_fallback();
  void reset();

  /// 从候选装甲板中挑选首个合法观测完成世界系位姿精修并初始化 `target`。
  bool acquire(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t, double omega_yaw,
    double omega_pitch, TrackState & target, bool presolved = false);

  /// 执行一步预测与主批/兜底批联合匹配更新（含错分类连胜自动纠偏）。
  bool update(
    std::list<Armor> & armors, const std::optional<io::ChassisState> & cs,
    std::chrono::steady_clock::time_point t, double omega_yaw, double omega_pitch,
    TrackState & target, bool presolved = false);

  const EkfParams & ekf_params() const { return ekf_params_; }
  int armor_num_for(ArmorName name) const;
  int fallback_name_streak() const { return fallback_name_streak_; }
  int primary_hit_count() const { return primary_hit_count_; }
  std::optional<Eigen::Vector2d> ego_acc() const { return ego_acc_; }

  static bool is_solved_valid(const Armor & a);
  static std::optional<Eigen::Vector2d> world_acc(
    const io::ChassisState & cs, const Eigen::Matrix3d & rotation);

private:
  struct RobotConfig
  {
    double radius = 0.2;
    int armor_num = 4;
    Eigen::VectorXd p0;
  };

  Solver & solver_;
  EkfParams ekf_params_{};
  RobotConfig outpost_cfg_{};
  RobotConfig base_cfg_{};
  RobotConfig normal_cfg_{};

  std::optional<Eigen::Vector2d> ego_acc_;
  ArmorName fallback_cand_name_ = ArmorName::not_armor;
  int fallback_name_streak_ = 0;
  int primary_hit_count_ = 0;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_UPDATER_HPP
