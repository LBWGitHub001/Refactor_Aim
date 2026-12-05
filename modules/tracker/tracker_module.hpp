#ifndef MODULES_TRACKER_TRACKER_MODULE_HPP
#define MODULES_TRACKER_TRACKER_MODULE_HPP

#include <memory>

#ifdef AUTO_AIM_WITH_ALGO
#include "kalman_markers.hpp"
#include "tasks/auto_aim/tracker/tracker.hpp"
#include "tools/img_tools.hpp"
#endif
#include "io/gimbal/gimbal_link.hpp"
#include "modules/topics.hpp"
#include "modules/tact.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 输入触发听检测。规划画点走第二条 InPort，不当门铃。
template <typename App>
struct TrackerModule : tact::Module<
                         App,
                         tact::InputTrigger<DetToTrack>,
                         tact::InPort<ArmorFrame, DetToTrack>,
                         tact::InPort<AimDebug, PlanToDraw>,
                         tact::OutPort<TrackFrame, TrackToPlan>>
{
  using Base = tact::Module<
    App,
    tact::InputTrigger<DetToTrack>,
    tact::InPort<ArmorFrame, DetToTrack>,
    tact::InPort<AimDebug, PlanToDraw>,
    tact::OutPort<TrackFrame, TrackToPlan>>;
  using typename Base::Port;
  using typename Base::GlobalAccess;
  using ParamsBus = tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>;

  ParamsBus::ReadOnly params_;
  io::GimbalLink & gimbal;

  /// @param parent 装配根
  /// @param link 云台查询接口，禁止通过 parent() 找兄弟模块
  explicit TrackerModule(App & parent, io::GimbalLink & link) : Base(parent), gimbal(link) {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame)
  {
    this->Port::template send<TrackToPlan>(std::move(frame));
  }

  void init() override
  {
    CREATE_GLOBAL_BUS(params_);
#ifdef AUTO_AIM_WITH_ALGO
    tracker_ = std::make_unique<auto_aim::Tracker>(params_.value());
#endif
  }

  void run() override
  {
    const ArmorFrame * in = this->Port::template get<DetToTrack>();
    if (in == nullptr) {
      return;
    }
    TrackFrame out;
    out.armors = in->armors;
#ifdef AUTO_AIM_WITH_ALGO
    if (tracker_ != nullptr) {
      auto armors = in->armors;
      const Eigen::Quaterniond q = gimbal.q(in->image.timestamp);
      auto targets = tracker_->track(armors, in->image.timestamp, q);
      if (!targets.empty()) {
        out.target = targets.front();
      }
#ifdef AUTO_AIM_WITH_OMNISCOPE
      cv::Mat canvas = in->image.img.clone();
      if (out.target.has_value()) {
        omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
        for (const Eigen::Vector4d & xyza : out.target->armor_xyza_list()) {
          auto image_points = tracker_->solver().reproject_armor(
            xyza.head(3), xyza[3], out.target->armor_type, out.target->name);
          tools::draw_points(canvas, image_points, {0, 255, 0});
        }
      }
      const AimDebug * aim = this->Port::template get<PlanToDraw>();
      if (aim != nullptr && aim->valid && out.target.has_value()) {
        auto image_points = tracker_->solver().reproject_armor(
          aim->xyza.head(3), aim->xyza[3], out.target->armor_type, out.target->name);
        tools::draw_points(canvas, image_points, {0, 0, 255});
      }
      if (!canvas.empty()) {
        omniscope::plot_image(canvas, {{"name", "reprojection"}});
      }
#endif
    }
#endif
    this->Port::template send<TrackToPlan>(std::move(out));
  }

 private:
#ifdef AUTO_AIM_WITH_ALGO
  std::unique_ptr<auto_aim::Tracker> tracker_;
#endif
};

}  // namespace modules

#endif  // MODULES_TRACKER_TRACKER_MODULE_HPP
