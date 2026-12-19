#pragma once

// 模板实现随模块声明一起实例化。
#include "tracker.h"

namespace modules
{
template <typename App>
void TrackerModule<App>::run()
{
  const ArmorFrame * in = this->Port::template get<TargetToTrack>();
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
  std::list<auto_aim::Armor> selected =
    auto_aim::Target::select(in->armors, kalman.identity(in->image.timestamp));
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
        auto image_points =
          solver->reproject_armor(xyza.head(3), xyza[3], out.target->armor_type, out.target->name);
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
}  // namespace modules
