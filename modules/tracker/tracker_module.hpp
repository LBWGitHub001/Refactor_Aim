#ifndef MODULES_TRACKER_TRACKER_MODULE_HPP
#define MODULES_TRACKER_TRACKER_MODULE_HPP

#include "io/gimbal/gimbal_link.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "track_process.hpp"

#ifdef AUTO_AIM_WITH_ALGO
#include "kalman_markers.hpp"
#include "tools/img_tools.hpp"
#endif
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

  io::GimbalLink & gimbal;
  TrackProcess<App> track;

  /// @param parent 装配根
  /// @param link 云台查询接口，禁止通过 parent() 找兄弟模块
  explicit TrackerModule(App & parent, io::GimbalLink & link)
  : Base(parent), gimbal(link), track(*this)
  {}

  /// 测试用：直接往规划槽写一份目标，不经过检测。
  void inject(TrackFrame frame)
  {
    this->Port::template send<TrackToPlan>(std::move(frame));
  }

  void run() override
  {
    const ArmorFrame * in = this->Port::template get<DetToTrack>();
    if (in == nullptr) {
      return;
    }
    TrackFrame out = track.apply(*in, gimbal);
#ifdef AUTO_AIM_WITH_ALGO
#ifdef AUTO_AIM_WITH_OMNISCOPE
    auto_aim::Tracker * tracker = track.tracker();
    if (tracker != nullptr) {
      cv::Mat canvas = in->image.img.clone();
      if (out.target.has_value()) {
        omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
        for (const Eigen::Vector4d & xyza : out.target->armor_xyza_list()) {
          auto image_points = tracker->solver().reproject_armor(
            xyza.head(3), xyza[3], out.target->armor_type, out.target->name);
          tools::draw_points(canvas, image_points, {0, 255, 0});
        }
      }
      const AimDebug * aim = this->Port::template get<PlanToDraw>();
      if (aim != nullptr && aim->valid && out.target.has_value()) {
        auto image_points = tracker->solver().reproject_armor(
          aim->xyza.head(3), aim->xyza[3], out.target->armor_type, out.target->name);
        tools::draw_points(canvas, image_points, {0, 0, 255});
      }
      if (!canvas.empty()) {
        omniscope::plot_image(canvas, {{"name", "reprojection"}});
      }
    }
#endif
#endif
    this->Port::template send<TrackToPlan>(std::move(out));
  }
};

}  // namespace modules

#endif  // MODULES_TRACKER_TRACKER_MODULE_HPP
