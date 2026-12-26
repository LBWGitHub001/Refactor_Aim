#include "modules/armor_tracker/armor_tracker.h"

#include <cstdint>

namespace modules
{
void ArmorTracker::init()
{
  this->InitBus(track_viz_bus_);
}

void ArmorTracker::run()
{
  const ArmorFrame * obs = this->template get<"ArmorObservations">();
  if (obs == nullptr) {
    return;
  }
  ArmorFrame filtered = filter.apply(*obs);
  const auto pose = tracker.samples.at(filtered.image.timestamp);
  last_q_time = filtered.image.timestamp;
  last_q = pose ? pose->q : Eigen::Quaterniond::Identity();
  TrackFrame out = tracker.apply(filtered, pose);
  if (track_viz_bus_.bound() && pose.has_value()) {
    TrackVizFrame viz;
    viz.ref = FrameRef{
      static_cast<std::uint64_t>(filtered.image.id),
      filtered.image.timestamp,
      filtered.image.fps};
    viz.q_imu = last_q;
    viz.armors = out.armors;
    viz.target = out.target;
    track_viz_bus_.put(to_ts(filtered.image.timestamp), std::move(viz));
  }
  this->template send<"TrackedTarget">(std::move(out));
}
}  // namespace modules
