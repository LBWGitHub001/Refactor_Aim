#pragma once

#include <optional>
#include <omniscope/omniscope.hpp>
#include "methods/tracker/kalman_markers.hpp"
#include "tools/math_tools.hpp"

#include "methods/planner/planner.hpp"
#include "methods/tracker/tracker.hpp"
#include "modules/frame_pipeline.hpp"
#include "modules/detector/frame.hpp"
#include "tools/img_tools.hpp"

#include "modules/mpc_sample.hpp"

namespace modules
{
/// 跟踪器引用求解器，两者由同一过程持有并按相反顺序释放。
template <typename Parent, typename Policy>
struct TrackingProcess : tact::Process<Parent>
{
  using tact::Process<Parent>::Process;
  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;

  using typename tact::Process<Parent>::GlobalAccess;
  SerialSamples samples;

  tact::GlobalBus<auto_aim::TrackParams, TrackParamsTopic>::ReadOnly params;
  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    if constexpr (Policy::kChassis) {
      CREATE_GLOBAL_BUS(samples.chassis);
      CREATE_GLOBAL_BUS(samples.reference);
    }
    CREATE_GLOBAL_BUS(params);
    solver = std::make_unique<auto_aim::Solver>(params.value());
    tracker = std::make_unique<auto_aim::Tracker>(params.value(), *solver);
  }

  TrackingSample apply(const ArmorFrame & frame)
  {
    TrackingSample sample;
    sample.armors = frame.armors;
    const auto pose = samples.at(frame.image.timestamp);
    if (!pose) return sample;
    solver->set_R_gimbal2world(pose->q);
    auto targets = Policy::track(samples, *tracker, sample.armors, frame.image.timestamp);
    if (!targets.empty()) {
      sample.target = targets.front();
    }
    return sample;
  }

  void draw(cv::Mat img, const auto_aim::TrackState & target, const Eigen::Vector4d * projection)
  {
    for (const auto & xyza : target.armor_xyza_list()) {
      auto points =
        solver->reproject_armor(xyza.head<3>(), xyza[3], target.armor_type, target.name);
      tools::draw_points(img, points, {0, 255, 0});
    }
    if (projection) {
      auto points = solver->reproject_armor(
        projection->head<3>(), (*projection)[3], target.armor_type, target.name);
      tools::draw_points(img, points, {0, 0, 255});
    }
  }
};
}  // namespace modules
