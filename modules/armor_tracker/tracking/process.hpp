#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include "methods/tracker/tracker.hpp"
#include "modules/armor_tracker/fsm_state.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/topics.hpp"
#include "tools/img_tools.hpp"

namespace modules
{

struct ArmorTracker;

/// 跟踪器引用求解器，两者由同一过程持有并按相反顺序释放。
struct ArmorTrackingProcess : tact::Process<ArmorTracker>
{
  using Base = tact::Process<ArmorTracker>;

  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;
  SerialSamples samples;
  tact::LocalRW<TrackerFsmState, "TrackerState"> fsm_state;
  tact::ParamReader params;
  auto_aim::TrackParams track_params;
  std::uint64_t generation = ~std::uint64_t{0};

  /// @param parent 父跟踪 Module
  explicit ArmorTrackingProcess(ArmorTracker & parent) : Base(parent) {}

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(samples.chassis);
    this->InitBus(samples.reference);
    this->InitBus(fsm_state);
    this->initParam(params);
    track_params = assemble_track(params.value());
    generation = params.value().generation();
    solver = std::make_unique<auto_aim::Solver>(track_params);
    tracker = std::make_unique<auto_aim::Tracker>(track_params, *solver);
    fsm_state.put(TrackerFsmState{tracker->state(), tracker->state()});
  }

  /// 用图像时刻的云台姿态解算并跟踪。没有姿态时只回传本帧装甲板。
  ///
  /// @param frame 选板后的装甲板帧
  /// @return 最新目标可为空；规划空目标时不下发
  TrackFrame apply(const ArmorFrame & frame)
  {
    if (params.value().advanced(generation)) {
      track_params = assemble_track(params.value());
      solver->apply_params(track_params);
      tracker->apply_params(track_params);
    }
    TrackFrame out;
    out.armors = frame.armors;
    const auto pose = samples.at(frame.image.timestamp);
    if (!pose) {
      return out;
    }
    solver->set_R_gimbal2world(pose->q);
    std::optional<io::ChassisState> cs;
    if (auto sample = samples.chassis.at(to_ts(frame.image.timestamp))) {
      cs = *sample->get();
    }
    const auto * latest_rs = samples.reference.latest();
    io::ReferenceState rs = latest_rs ? *latest_rs : io::ReferenceState{};
    auto targets = (cs.has_value() || latest_rs != nullptr)
                     ? tracker->track(out.armors, frame.image.timestamp, rs, cs)
                     : tracker->track(out.armors, frame.image.timestamp);
    const auto prev = fsm_state.get_or(TrackerFsmState{}).state;
    fsm_state.put(TrackerFsmState{tracker->state(), prev});
    if (!targets.empty()) {
      out.target = targets.front();
    }
    return out;
  }

  /// 把当前目标和规划瞄准点画回原图。
  ///
  /// @param img 本帧图像
  /// @param target 当前跟踪状态
  /// @param projection 规划瞄准点；空指针表示本拍不画红框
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
