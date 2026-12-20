#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include "methods/tracker/tracker.hpp"
#include "modules/detector/frame.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/params/assemble.hpp"
#include "modules/topics.hpp"
#include "tools/img_tools.hpp"

namespace modules
{

template <typename App, typename Policy>
struct ArmorTracker;

/// 跟踪器引用求解器，两者由同一过程持有并按相反顺序释放。
template <typename App, typename Policy>
struct ArmorTrackingProcess : tact::Process<ArmorTracker<App, Policy>>
{
  using Base = tact::Process<ArmorTracker<App, Policy>>;
  using typename Base::GlobalAccess;
  using TableBus = tact::GlobalBus<ParamTable, ParamTopic>;

  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;
  SerialSamples samples;
  TableBus::ReadOnly table;
  auto_aim::TrackParams track_params;
  std::uint64_t generation = ~std::uint64_t{0};

  /// @param parent 父跟踪 Module
  explicit ArmorTrackingProcess(ArmorTracker<App, Policy> & parent) : Base(parent) {}

  void init() override
  {
    CREATE_GLOBAL_BUS(samples.gimbal);
    if constexpr (Policy::kChassis) {
      CREATE_GLOBAL_BUS(samples.chassis);
      CREATE_GLOBAL_BUS(samples.reference);
    }
    CREATE_GLOBAL_BUS(table);
    track_params = assemble_track(table.value());
    generation = table.value().generation();
    solver = std::make_unique<auto_aim::Solver>(track_params);
    tracker = std::make_unique<auto_aim::Tracker>(track_params, *solver);
  }

  /// 用图像时刻的云台姿态解算并跟踪。没有姿态时只回传本帧装甲板。
  ///
  /// @param frame 选板后的装甲板帧
  /// @return 最新目标可为空；规划空目标时不下发
  TrackFrame apply(const ArmorFrame & frame)
  {
    if (table.value().advanced(generation)) {
      track_params = assemble_track(table.value());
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
    auto targets = Policy::track(samples, *tracker, out.armors, frame.image.timestamp);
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
