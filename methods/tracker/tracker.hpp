#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>

#include "Driver/serial_bus/protocol.hpp"
#include "methods/armor.hpp"
#include "methods/omniperception/detection.hpp"
#include "methods/params/track_params.hpp"
#include "methods/tracker/solver/solver.hpp"
#include "methods/tracker/track_state.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(const TrackParams & params, Solver & solver);

  /// 写回丢失计数和 EKF 噪声。正在跟踪的目标只更新前哨站定锚门限。
  ///
  /// @param params 按名组装后的跟踪参数
  void apply_params(const TrackParams & params);

  std::string state() const;

  /// @param cs 下位机已取负的云台系补偿量，单位 m/s²
  /// @param rotation 云台到世界系的旋转
  /// @return 世界系水平投影，非有限输入返回空。无共享状态。
  static std::optional<Eigen::Vector2d> world_acc(
    const io::ChassisState & cs, const Eigen::Matrix3d & rotation);

  /// @return 当前跟踪帧实际使用的世界系水平补偿，未应用时为空。仅跟踪线程读取。
  std::optional<Eigen::Vector2d> ego_acc() const { return ego_acc_; }

  std::list<TrackState> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    std::optional<io::ChassisState> cs = std::nullopt);

  std::list<TrackState> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    io::ReferenceState & reference_state, std::optional<io::ChassisState> cs = std::nullopt);

  std::tuple<omniperception::DetectionResult, std::list<TrackState>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, std::optional<io::ChassisState> cs = std::nullopt);

private:
  struct RobotConfig
  {
    double radius;
    int armor_num;
    Eigen::VectorXd p0;
  };

  std::optional<Eigen::Vector2d> ego_acc_;
  Solver & solver_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  std::string state_, pre_state_;
  TrackState target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  ArmorPriority omni_target_priority_;

  EkfParams ekf_params_;
  RobotConfig outpost_cfg_;
  RobotConfig base_cfg_;
  RobotConfig normal_cfg_;

  std::optional<ArmorName> last_armor_name_;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(
    std::list<Armor> & armors, std::optional<io::ChassisState> cs,
    std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP