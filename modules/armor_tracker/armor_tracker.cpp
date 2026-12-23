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
  last_q = Eigen::Quaterniond::Identity();
  if (const auto pose = process.samples.at(selected.ref.timestamp)) {
    last_q = pose->q;
  }
  TrackFrame out = process.apply(selected);

  if (track_viz_bus_.valid()) {
    TrackVizFrame viz;
    viz.ref = selected.ref;
    viz.R_gimbal2world = last_q.toRotationMatrix();
    viz.armors = out.armors;
    viz.target = out.target;
    track_viz_bus_.put(tact::to_ts(selected.ref.timestamp), std::move(viz));
  }

  this->Port::template send<TrackToPlan>(std::move(out));
}
}  // namespace modules
