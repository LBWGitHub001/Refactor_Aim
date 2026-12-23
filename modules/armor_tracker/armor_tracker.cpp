#pragma once

// 模板实现随模块声明一起实例化。
#include "armor_tracker.h"
#include "tact/core/data/timestamp.hpp"

namespace modules
{
template <typename App, typename Policy>
void ArmorTracker<App, Policy>::init()
{
  track_viz_bus_ = this->GlobalAccess::template CreateGlobalBus<TrackVizFrame, TrackVizTopic>();
}

template <typename App, typename Policy>
void ArmorTracker<App, Policy>::run()
{
  const ArmorFrame * frame = this->Port::template get<DetToTrack>();
  if (frame == nullptr) {
    return;
  }
  ArmorFrame selected = select.apply(*frame);
  last_q_time = selected.ref.timestamp;
  TrackFrame out = process.apply(selected);
  last_q = process.has_last_pose ? Eigen::Quaterniond(process.last_R_gimbal2world)
                                 : Eigen::Quaterniond::Identity();

  if (track_viz_bus_.valid()) {
    TrackVizFrame viz;
    viz.ref = selected.ref;
    viz.R_gimbal2world = process.last_R_gimbal2world;
    viz.armors = out.armors;
    viz.target = out.target;
    track_viz_bus_.put(tact::to_ts(selected.ref.timestamp), std::move(viz));
  }

  this->Port::template send<TrackToPlan>(std::move(out));
}
}  // namespace modules
