#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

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

  /// 写回丢失计数和 EKF/IMM 参数。正在跟踪的目标只更新前哨站定锚门限。
  void apply_params(const TrackParams & params);

  std::string state() const;

  const EkfParams & ekf_params() const { return ekf_params_; }
  int armor_num_for(ArmorName name) const;
  const TrackState & current_target() const { return target_; }
  int fallback_name_streak() const { return fallback_name_streak_; }
  int primary_hit_count() const { return primary_hit_count_; }

  static std::optional<Eigen::Vector2d> world_acc(
    const io::ChassisState & cs, const Eigen::Matrix3d & rotation);

  std::optional<Eigen::Vector2d> ego_acc() const { return ego_acc_; }

  std::list<TrackState> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    std::optional<io::ChassisState> cs = std::nullopt);

  std::list<TrackState> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    io::ReferenceState & reference_state, std::optional<io::ChassisState> cs = std::nullopt);

  std::list<TrackState> track_presolved(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    std::optional<io::ChassisState> cs = std::nullopt);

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

  std::list<TrackState> track_impl(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    std::optional<io::ChassisState> cs, bool presolved);

  void update_gimbal_omega(std::chrono::steady_clock::time_point t);
  void clear_fallback_cand();
  void reset_track_state();
  void state_machine(bool found);

  bool set_target(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool presolved = false);

  bool update_target(
    std::list<Armor> & armors, std::optional<io::ChassisState> cs,
    std::chrono::steady_clock::time_point t, bool presolved = false);

  std::optional<Eigen::Vector2d> ego_acc_;
  Solver & solver_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int detect_miss_count_ = 0;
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

  Eigen::Matrix3d last_R_gimbal2world_ = Eigen::Matrix3d::Identity();
  std::chrono::steady_clock::time_point last_gimbal_t_{};
  bool has_last_gimbal_R_ = false;
  double gimbal_omega_yaw_ = 0.0;
  double gimbal_omega_pitch_ = 0.0;

  ArmorName fallback_cand_name_ = ArmorName::not_armor;
  int fallback_name_streak_ = 0;
  int primary_hit_count_ = 0;

  std::optional<ArmorName> last_armor_name_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
