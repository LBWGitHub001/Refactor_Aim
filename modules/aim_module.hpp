#ifndef MODULES_AIM_MODULE_HPP
#define MODULES_AIM_MODULE_HPP

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/command.hpp"

#ifdef AUTO_AIM_WITH_ALGO
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#endif

#ifdef AUTO_AIM_WITH_PLANNER
#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/planner/planner.hpp"
#endif


namespace modules
{

/// Timer ~2ms，替代 CommandGener：取最新 Target，Aimer+Shooter，send Command。不持有 CBoard。
template <typename App, typename OutTopic = AimToUart>
struct AimModule : tact::Module<
                     App,
                     tact::Timer<2, std::chrono::milliseconds>,
                     tact::InPort<TargetFrame, TrackToAim>,
                     tact::OutPort<CommandPacket, OutTopic>>
{
  using Base = tact::Module<
    App,
    tact::Timer<2, std::chrono::milliseconds>,
    tact::InPort<TargetFrame, TrackToAim>,
    tact::OutPort<CommandPacket, OutTopic>>;
  using typename Base::Port;

  std::atomic<int> runs{0};
  std::atomic<bool> use_planner{false};

  explicit AimModule(App & parent, std::string config_path = {})
  : Base(parent), config_path_(std::move(config_path))
  {}

  void init() override
  {
#ifdef AUTO_AIM_WITH_ALGO
    if (!config_path_.empty()) {
      try {
        aimer_ = std::make_unique<auto_aim::Aimer>(config_path_);
        shooter_ = std::make_unique<auto_aim::Shooter>(config_path_);
      } catch (...) {
        aimer_.reset();
        shooter_.reset();
      }
    }
#endif
#ifdef AUTO_AIM_WITH_PLANNER
    if (use_planner.load() && !config_path_.empty()) {
      try {
        auto yaml = YAML::LoadFile(config_path_);
        if (yaml["fire_thresh"]) {
          planner_ = std::make_unique<auto_aim::Planner>(config_path_);
        }
      } catch (...) {
        planner_.reset();
      }
    }
#endif
  }

  void run() override
  {
    const TargetFrame * in = this->Port::template get<TrackToAim>();
    if (in == nullptr) {
      return;
    }
    const auto age = std::chrono::steady_clock::now() - in->timestamp;
    if (age > std::chrono::milliseconds(200) && in->timestamp.time_since_epoch().count() != 0) {
      return;
    }

    CommandPacket out;
    out.frame_id = in->id;
    out.seq = ++seq_;

#ifdef AUTO_AIM_WITH_ALGO
    if (aimer_ != nullptr) {
#ifdef AUTO_AIM_WITH_PLANNER
      if (use_planner.load() && planner_ != nullptr && !in->targets.empty()) {
        auto plan = planner_->plan(in->targets.front(), in->bullet_speed);
        out.cmd.control = plan.control;
        out.cmd.shoot = plan.fire;
        out.cmd.yaw = plan.yaw;
        out.cmd.pitch = plan.pitch;
      } else
#endif
      {
        out.cmd = aimer_->aim(in->targets, in->timestamp, in->bullet_speed);
        if (shooter_ != nullptr) {
          out.cmd.shoot = shooter_->shoot(out.cmd, *aimer_, in->targets, in->gimbal_pos);
        }
      }
      if (!in->targets.empty()) {
        const auto & x = in->targets.front().ekf_x();
        out.cmd.horizon_distance = std::sqrt(x[0] * x[0] + x[2] * x[2]);
      }
    } else
#endif
    {
      out.cmd.control = in->valid;
      out.cmd.shoot = in->valid;
      out.cmd.yaw = in->valid ? in->yaw + 0.1 : 0;
      out.cmd.pitch = in->valid ? in->pitch + 0.03 : 0;
    }

    runs.fetch_add(1);
    this->Port::template send<OutTopic>(std::move(out));
  }

 private:
  std::string config_path_;
  std::uint64_t seq_ = 0;
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Aimer> aimer_;
  std::unique_ptr<auto_aim::Shooter> shooter_;
#endif
#ifdef AUTO_AIM_WITH_PLANNER
  std::unique_ptr<auto_aim::Planner> planner_;
#endif
};

}  // namespace modules

#endif  // MODULES_AIM_MODULE_HPP
