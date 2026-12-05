#ifndef MODULES_TRACKER_TRACK_PROCESS_HPP
#define MODULES_TRACKER_TRACK_PROCESS_HPP

#include <memory>

#ifdef AUTO_AIM_WITH_ALGO
#include "tasks/auto_aim/tracker/tracker.hpp"
#endif
#include "io/gimbal/gimbal_link.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"

namespace modules
{

template <typename App>
struct TrackerModule;

/// 跟踪过程。挂在 TrackerModule 上，用父模块注入的云台查 `q(t)`。
template <typename App>
struct TrackProcess : tact::Process<TrackerModule<App>>
{
  using Base = tact::Process<TrackerModule<App>>;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>;

  ParamsBus::ReadOnly params_;

  /// @param parent 父跟踪 Module
  explicit TrackProcess(TrackerModule<App> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
#ifdef AUTO_AIM_WITH_ALGO
    tracker_ = std::make_unique<auto_aim::Tracker>(params_.value());
#endif
  }

  /// 用这一帧装甲板更新目标。
  ///
  /// @param in 检测输出，含图像时刻
  /// @param gimbal 父模块注入的云台，用来按图像时刻插值姿态
  /// @return 最新目标可为空
  TrackFrame apply(const ArmorFrame & in, io::GimbalLink & gimbal)
  {
    TrackFrame out;
    out.armors = in.armors;
#ifdef AUTO_AIM_WITH_ALGO
    if (tracker_ != nullptr) {
      auto armors = in.armors;
      const Eigen::Quaterniond q = gimbal.q(in.image.timestamp);
      auto targets = tracker_->track(armors, in.image.timestamp, q);
      if (!targets.empty()) {
        out.target = targets.front();
      }
    }
#else
    (void)gimbal;
#endif
    return out;
  }

#ifdef AUTO_AIM_WITH_ALGO
  /// 给父模块画重投影用。没有跟踪器则为空。
  auto_aim::Tracker * tracker() { return tracker_.get(); }
#endif

 private:
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Tracker> tracker_;
#endif
};

}  // namespace modules

#endif  // MODULES_TRACKER_TRACK_PROCESS_HPP
