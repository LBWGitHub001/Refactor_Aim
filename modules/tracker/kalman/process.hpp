#ifndef MODULES_TRACKER_KALMAN_PROCESS_HPP
#define MODULES_TRACKER_KALMAN_PROCESS_HPP

#include <chrono>
#include <list>
#include <numeric>
#include <optional>
#include <string>

#include <Eigen/Dense>

#ifdef AUTO_AIM_WITH_ALGO
#include "methods/tracker/track_state.hpp"
#endif
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif
#include "methods/armor.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "methods/target/target.hpp"
#include "tools/math_tools.hpp"

namespace modules
{

template <typename App>
struct TrackerModule;

/// 只做 EKF 和状态机。入参必须已经 solve；不再拿 `q`，不再调 `Solver`。
template <typename App>
struct KalmanProcess : tact::Process<TrackerModule<App>>
{
  using Base = tact::Process<TrackerModule<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>;

  ParamsBus::ReadOnly params_;

  /// @param parent 父跟踪 Module
  explicit KalmanProcess(TrackerModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
#ifdef AUTO_AIM_WITH_ALGO
    const auto_aim::TrackParams & p = params_.value();
    min_detect_count_ = p.min_detect_count;
    max_temp_lost_count_ = p.max_temp_lost_count;
    outpost_max_temp_lost_count_ = p.outpost_max_temp_lost_count;
    normal_temp_lost_count_ = p.max_temp_lost_count;
    ekf_params_ = p.ekf;
    outpost_cfg_ = to_cfg(p.outpost);
    base_cfg_ = to_cfg(p.base);
    normal_cfg_ = to_cfg(p.normal);
#endif
  }

  /// 消费候选帧时再读取身份，避免异步选板使用落后一帧的反馈。
  std::optional<auto_aim::ArmorIdentity> identity(std::chrono::steady_clock::time_point t) const
  {
#ifdef AUTO_AIM_WITH_ALGO
    if (state_ != "lost" && tools::delta_time(t, last_timestamp_) <= 0.1) {
      return auto_aim::ArmorIdentity{target_.name, target_.armor_type};
    }
#else
    (void)t;
#endif
    return std::nullopt;
  }

  /// 用已解算的板更新 EKF 和 lost/detecting/tracking/temp_lost/switching。
  ///
  /// @param solved PnP 之后的板；空表示这一帧没有可关联的观测
  /// @param t 图像时刻；`dt > 0.1` 时强制 lost
  /// @return 状态不是 lost 且未发散时的目标
  std::optional<auto_aim::TrackState> apply(
    const std::list<auto_aim::Armor> & solved, std::chrono::steady_clock::time_point t)
  {
#ifdef AUTO_AIM_WITH_ALGO
    const double dt = tools::delta_time(t, last_timestamp_);
    last_timestamp_ = t;

    if (state_ != "lost" && dt > 0.1) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("WARN", "[Tracker] Large dt: {:.3f}s", dt);
#endif
      state_ = "lost";
    }

    bool found = false;
    if (state_ == "lost") {
      found = set_target(solved, t);
    } else {
      found = update_target(solved, t);
    }

    state_machine(found);

    if (state_ != "lost" && target_.diverged()) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("DEBUG", "[Tracker] TrackState diverged!");
#endif
      state_ = "lost";
      return std::nullopt;
    }

    if (
      std::accumulate(
        target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
      (0.4 * target_.ekf().window_size)) {
#ifdef AUTO_AIM_WITH_OMNISCOPE
      omniscope::log("DEBUG", "[TrackState] Bad Converge Found!");
#endif
      state_ = "lost";
      return std::nullopt;
    }

    if (state_ == "lost") {
      return std::nullopt;
    }
    return target_;
#else
    (void)solved;
    (void)t;
    return std::nullopt;
#endif
  }

private:
#ifdef AUTO_AIM_WITH_ALGO
  struct RobotConfig
  {
    double radius = 0;
    int armor_num = 0;
    Eigen::VectorXd p0;
  };

  static RobotConfig to_cfg(const auto_aim::RobotParams & src)
  {
    RobotConfig cfg;
    cfg.radius = src.radius;
    cfg.armor_num = src.armor_num;
    cfg.p0 = Eigen::Map<const Eigen::VectorXd>(src.p0.data(), static_cast<int>(src.p0.size()));
    return cfg;
  }

  /// 与原 Tracker::state_machine 相同。
  void state_machine(bool found)
  {
    if (state_ == "lost") {
      if (!found) {
        return;
      }
      state_ = "detecting";
      detect_count_ = 1;
    } else if (state_ == "detecting") {
      if (found) {
        detect_count_++;
        if (detect_count_ >= min_detect_count_) {
          state_ = "tracking";
        }
      } else {
        detect_count_ = 0;
        state_ = "lost";
      }
    } else if (state_ == "tracking") {
      if (found) {
        return;
      }
      temp_lost_count_ = 1;
      state_ = "temp_lost";
    } else if (state_ == "switching") {
      if (found) {
        state_ = "detecting";
      } else {
        temp_lost_count_++;
        if (temp_lost_count_ > 200) {
          state_ = "lost";
        }
      }
    } else if (state_ == "temp_lost") {
      if (found) {
        state_ = "tracking";
      } else {
        temp_lost_count_++;
        if (target_.name == auto_aim::ArmorName::outpost) {
          max_temp_lost_count_ = outpost_max_temp_lost_count_;
        } else {
          max_temp_lost_count_ = normal_temp_lost_count_;
        }
        if (temp_lost_count_ > max_temp_lost_count_) {
          state_ = "lost";
        }
      }
    }
  }

  /// 原 `set_target` 后半：板已经含 xyz/yaw，只按兵种选初值构造 TrackState。
  bool set_target(
    const std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t)
  {
    if (armors.empty()) {
      return false;
    }
    const auto_aim::Armor & armor = armors.front();
    const RobotConfig * cfg = &normal_cfg_;
    if (armor.name == auto_aim::ArmorName::outpost) {
      cfg = &outpost_cfg_;
    } else if (armor.name == auto_aim::ArmorName::base) {
      cfg = &base_cfg_;
    }
    target_ = auto_aim::TrackState(armor, t, cfg->radius, cfg->armor_num, cfg->p0, ekf_params_);
    if (armor.name == auto_aim::ArmorName::outpost) {
      target_.set_outpost_anchor_params(
        ekf_params_.outpost_anchor_enabled, ekf_params_.outpost_anchor_min_count,
        ekf_params_.outpost_anchor_sigma_gate);
    }
    return true;
  }

  /// 原 `update_target` 后半：先 predict，再对每块只 `TrackState::update`。
  bool update_target(
    const std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t)
  {
    target_.predict(t);
    if (armors.empty()) {
      return false;
    }
    bool corrected = false;
    for (const auto & armor : armors) {
      if (auto id = auto_aim::Target::associate(armor, target_.armor_xyza_list())) {
        target_.update(armor, *id);
        corrected = true;
      }
    }
    return corrected;
  }

  int min_detect_count_ = 0;
  int max_temp_lost_count_ = 0;
  int detect_count_ = 0;
  int temp_lost_count_ = 0;
  int outpost_max_temp_lost_count_ = 0;
  int normal_temp_lost_count_ = 0;
  std::string state_{"lost"};
  auto_aim::TrackState target_;
  std::chrono::steady_clock::time_point last_timestamp_{std::chrono::steady_clock::now()};
  auto_aim::EkfParams ekf_params_{};
  RobotConfig outpost_cfg_;
  RobotConfig base_cfg_;
  RobotConfig normal_cfg_;
#endif
};

}  // namespace modules

#endif  // MODULES_TRACKER_KALMAN_PROCESS_HPP
