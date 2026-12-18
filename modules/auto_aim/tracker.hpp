#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>

#include "modules/hardware/protocol.hpp"
#include "modules/armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "modules/omniperception/perceptron.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;

  /// @param cs 下位机已取负的云台系补偿量，单位 m/s²
  /// @param rotation 云台到世界系的旋转
  /// @return 世界系水平投影，非有限输入返回空。无共享状态。
  static std::optional<Eigen::Vector2d> world_acc(
    const io::ChassisState & cs, const Eigen::Matrix3d & rotation);

  /// @return 当前跟踪帧实际使用的世界系水平补偿，未应用时为空。仅跟踪线程读取。
  std::optional<Eigen::Vector2d> ego_acc() const { return ego_acc_; }

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    std::optional<io::ChassisState> cs = std::nullopt, bool use_enemy_color = true);

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    io::ReferenceState & reference_state, std::optional<io::ChassisState> cs = std::nullopt,
    bool use_enemy_color = true);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, std::optional<io::ChassisState> cs = std::nullopt,
    bool use_enemy_color = true);

private:
  struct RobotConfig
  {
    double radius;
    int armor_num;
    Eigen::VectorXd p0;
  };

  std::optional<Eigen::Vector2d> ego_acc_;
  Solver & solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  std::string state_, pre_state_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  ArmorPriority omni_target_priority_;

  EkfParams ekf_params_;
  RobotConfig outpost_cfg_;
  RobotConfig base_cfg_;
  RobotConfig normal_cfg_;

  ArmorName last_armor_name_;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(
    std::list<Armor> & armors, std::optional<io::ChassisState> cs, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP