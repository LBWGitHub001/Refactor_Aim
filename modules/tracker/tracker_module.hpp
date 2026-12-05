#ifndef MODULES_TRACKER_TRACKER_MODULE_HPP
#define MODULES_TRACKER_TRACKER_MODULE_HPP

#include <chrono>
#include <list>
#include <optional>
#include <utility>

#include <Eigen/Geometry>

#include "kalman_process.hpp"
#include "modules/tact.hpp"
#include "modules/topics.hpp"
#include "pnp_process.hpp"
#include "select_process.hpp"

#ifdef AUTO_AIM_WITH_ALGO
#include "kalman_markers.hpp"
#include "tools/img_tools.hpp"
#endif
#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <omniscope/omniscope.hpp>
#endif

namespace modules
{

/// 输入触发听检测。同一次 `run` 里顺序选板、PnP、Kalman，不新增端口。
/// 规划画点走第二条 InPort，不当门铃。姿态从 GimbalStateMemory `at(图像时刻)` 取。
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
  using GimbalBus = tact::GlobalBus<io::GimbalState, GimbalStateTopic>;

  GimbalBus::ReadOnly gimbal_state_;
  SelectProcess<App> select;
  PnpProcess<App> pnp;
  KalmanProcess<App> kalman;
  std::chrono::steady_clock::time_point last_q_time{};
  Eigen::Quaterniond last_q{Eigen::Quaterniond::Identity()};

  /// @param parent 装配根
  explicit TrackerModule(App & parent)
  : Base(parent), select(*this), pnp(*this), kalman(*this)
  {}

  void init() override { gimbal_state_ = this->parent().gimbal_states; }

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
    TrackFrame out;
    out.armors = in->armors;
    last_q_time = in->image.timestamp;
    last_q = Eigen::Quaterniond::Identity();
    if (auto hit = gimbal_state_.at(to_ts(in->image.timestamp))) {
      last_q = hit->get()->q;
    }
    std::list<auto_aim::Armor> selected = select.apply(in->armors, kalman.hint());
    std::list<auto_aim::Armor> solved = pnp.apply(std::move(selected), last_q);
    out.target = kalman.apply(solved, in->image.timestamp);
#ifdef AUTO_AIM_WITH_ALGO
#ifdef AUTO_AIM_WITH_OMNISCOPE
    auto_aim::Solver * solver = pnp.solver();
    if (solver != nullptr) {
      cv::Mat canvas = in->image.img.clone();
      if (out.target.has_value()) {
        omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
        for (const Eigen::Vector4d & xyza : out.target->armor_xyza_list()) {
          auto image_points = solver->reproject_armor(
            xyza.head(3), xyza[3], out.target->armor_type, out.target->name);
          tools::draw_points(canvas, image_points, {0, 255, 0});
        }
      }
      const AimDebug * aim = this->Port::template get<PlanToDraw>();
      if (aim != nullptr && aim->valid && out.target.has_value()) {
        auto image_points = solver->reproject_armor(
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
