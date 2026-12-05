#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <chrono>
#include <list>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "solver/solver.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/target.hpp"
#include "track_params.hpp"

namespace auto_aim
{

class Tracker
{
 public:
  /// 自己持有解算器。参数来自总线，不再打开配置文件。
  explicit Tracker(const TrackParams & params);

  std::string state() const;

  /// 先用 `q` 设云台到世界的旋转，再选板和滤波。
  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    const Eigen::Quaterniond & q);

  Solver & solver() { return solver_; }
  const Solver & solver() const { return solver_; }

 private:
  struct RobotConfig
  {
    double radius = 0;
    int armor_num = 0;
    Eigen::VectorXd p0;
  };

  Solver solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  std::string state_;
  std::string pre_state_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  EkfParams ekf_params_;
  RobotConfig outpost_cfg_;
  RobotConfig base_cfg_;
  RobotConfig normal_cfg_;
  ArmorName last_armor_name_;

  static RobotConfig to_cfg(const RobotParams & src);

  void state_machine(bool found);
  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
