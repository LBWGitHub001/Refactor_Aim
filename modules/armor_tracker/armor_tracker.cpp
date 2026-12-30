#include "modules/armor_tracker/armor_tracker.h"

#include <cstdint>

namespace modules
{
FilterProcess::FilterProcess(ArmorTracker & parent) : Base(parent) {}

void FilterProcess::init()
{
  this->initParam(params);
  target = assemble_target(params.value());
  generation = params.value().generation();
}

ArmorTrackingProcess::ArmorTrackingProcess(ArmorTracker & parent) : Base(parent) {}

void ArmorTrackingProcess::init()
{
  this->InitBus(samples.gimbal);
  this->InitBus(samples.chassis);
  this->InitBus(samples.reference);
  this->InitBus(fsm_state);
  this->initParam(params);
  track_params = assemble_track(params.value());
  generation = params.value().generation();
  solver = std::make_unique<auto_aim::Solver>(track_params);
  updater = std::make_unique<auto_aim::TargetUpdater>(track_params, *solver);
  target.set_outpost_anchor_params(
    track_params.ekf.outpost_anchor_enabled, track_params.ekf.outpost_anchor_min_count,
    track_params.ekf.outpost_anchor_sigma_gate);
  updater->reset();
  fsm_state.put(TrackerFsmState{});
}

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
  nlohmann::json debug;
  debug["ekf_x"] = out.target.value().ekf().x[0];
  debug["ekf_y"] = out.target.value().ekf().x[1];
  debug["ekf_z"] = out.target.value().ekf().x[2];
  omniscope::plot(debug);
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
