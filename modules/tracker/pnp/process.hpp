#ifndef MODULES_TRACKER_PNP_PROCESS_HPP
#define MODULES_TRACKER_PNP_PROCESS_HPP

#include <list>
#include <memory>

#include <Eigen/Geometry>

#ifdef AUTO_AIM_WITH_ALGO
#include "methods/tracker/solver/solver.hpp"
#endif
#include "methods/armor.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

template <typename App>
struct TrackerModule;

/// 只做 PnP。对选中的每块板 `Solver::solve`；不入队、不 predict、不管状态机。
template <typename App>
struct PnpProcess : tact::Process<TrackerModule<App>>
{
  using Base = tact::Process<TrackerModule<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>;

  ParamsBus::ReadOnly params_;

  /// @param parent 父跟踪 Module
  explicit PnpProcess(TrackerModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
#ifdef AUTO_AIM_WITH_ALGO
    solver_ = std::make_unique<auto_aim::Solver>(params_.value());
#endif
  }

  /// 用图像时刻的云台姿态设 `R_gimbal2world`，再对每块板做 IPPE 选解和 4-DOF BA。
  ///
  /// @param selected 选板给出的 2D 板，可为空
  /// @param q 云台到世界的四元数，通常来自 `GimbalStateMemory::at(图像时刻)`
  /// @return 写好 xyz/yaw 的板；空输入原样返回空
  std::list<auto_aim::Armor> apply(
    std::list<auto_aim::Armor> selected, const Eigen::Quaterniond & q)
  {
#ifdef AUTO_AIM_WITH_ALGO
    if (solver_ == nullptr) {
      return selected;
    }
    solver_->set_R_gimbal2world(q);
    for (auto_aim::Armor & armor : selected) {
      solver_->solve(armor);
    }
#else
    (void)q;
#endif
    return selected;
  }

#ifdef AUTO_AIM_WITH_ALGO
  /// 给父模块画重投影用。没有解算器则为空。
  auto_aim::Solver * solver() { return solver_.get(); }
#endif

private:
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Solver> solver_;
#endif
};

}  // namespace modules

#endif  // MODULES_TRACKER_PNP_PROCESS_HPP
