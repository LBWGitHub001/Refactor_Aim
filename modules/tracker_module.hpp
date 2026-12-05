#ifndef MODULES_TRACKER_MODULE_HPP
#define MODULES_TRACKER_MODULE_HPP

#include <atomic>
#include <memory>
#include <string>
#include <utility>

#include "modules/bus_util.hpp"
#include "modules/topics.hpp"
#include "tact/tact.hpp"
#include "types/chassis.hpp"
#include "types/gimbal_pose.hpp"

#ifdef AUTO_AIM_WITH_ALGO
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#endif


namespace modules
{

template <typename App>
struct TrackerModule : tact::Module<
                         App,
                         tact::InputTrigger<DetToTrack>,
                         tact::InPort<ArmorFrame, DetToTrack>,
                         tact::OutPort<TargetFrame, TrackToAim>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<DetToTrack>,
    tact::InPort<ArmorFrame, DetToTrack>,
    tact::OutPort<TargetFrame, TrackToAim>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;

  tact::GlobalBus<types::GimbalPose, PoseByTime> * gimbal = nullptr;
  tact::GlobalBus<OmniArmorList, Omni0Latest> * omni0 = nullptr;
  tact::GlobalBus<OmniArmorList, Omni1Latest> * omni1 = nullptr;
  tact::GlobalBus<types::ChassisState, ChassisByTime> * chassis = nullptr;

  std::atomic<int> runs{0};
  std::atomic<int> last_frame{-1};

  explicit TrackerModule(App & parent, std::string config_path = {})
  : Base(parent), config_path_(std::move(config_path))
  {}

  void init() override
  {
    CREATE_GLOBAL_BUS(gimbal);
    CREATE_GLOBAL_BUS(omni0);
    CREATE_GLOBAL_BUS(omni1);
    CREATE_GLOBAL_BUS(chassis);
#ifdef AUTO_AIM_WITH_ALGO
    if (!config_path_.empty()) {
      try {
        solver_ = std::make_unique<auto_aim::Solver>(config_path_);
        tracker_ = std::make_unique<auto_aim::Tracker>(config_path_, *solver_);
      } catch (...) {
        solver_.reset();
        tracker_.reset();
      }
    }
#endif
  }

  void run() override
  {
    const ArmorFrame * in = this->Port::template get<DetToTrack>();
    if (in == nullptr) {
      return;
    }
    TargetFrame out;
    out.id = in->id;
    out.timestamp = in->timestamp;
    out.bullet_speed = this->parent().cboard.bullet_speed.load();

    const types::GimbalPose * pose = nullptr;
    if (gimbal != nullptr) {
      if (auto h = gimbal->at(to_ts(in->timestamp))) {
        pose = h->get();
      } else {
        pose = gimbal->latest();
      }
    }
    if (pose != nullptr) {
      out.gimbal_pos = Eigen::Vector3d(pose->yaw, pose->pitch, 0);
      out.bullet_speed = pose->bullet_speed > 0 ? pose->bullet_speed : out.bullet_speed;
    }

    OmniArmorList omni{};
    if (auto a = get_latest(omni0); a && a->valid) {
      omni = *a;
    } else if (auto b = get_latest(omni1); b && b->valid) {
      omni = *b;
    }

#ifdef AUTO_AIM_WITH_ALGO
    if (tracker_ != nullptr && solver_ != nullptr) {
      if (pose != nullptr) {
        solver_->set_R_gimbal2world(pose->q);
      }
      auto armors = in->armors;
      auto [hint, targets] = tracker_->track(
        armors, in->timestamp, omni.armors, omni.delta_yaw, omni.delta_pitch);
      out.targets = std::move(targets);
      out.valid = !out.targets.empty();
      (void)hint;
    }
#endif
    if (!out.valid && in->valid) {
      out.valid = true;
      out.yaw = in->yaw;
      out.pitch = in->pitch;
      out.distance = in->distance;
    }
    last_frame.store(out.id);
    runs.fetch_add(1);
    this->Port::template send<TrackToAim>(std::move(out));
  }

 private:
  std::string config_path_;
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Solver> solver_;
  std::unique_ptr<auto_aim::Tracker> tracker_;
#endif
};

}  // namespace modules

#endif  // MODULES_TRACKER_MODULE_HPP
