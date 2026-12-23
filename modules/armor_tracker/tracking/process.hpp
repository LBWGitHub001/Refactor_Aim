#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "methods/tracker/tracker.hpp"
#include "modules/detector/frame.hpp"
#include "modules/frame_pipeline.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tf/frames.hpp"
#include "modules/topics.hpp"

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
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;

  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;
  SerialSamples samples;
  tact::tf::TfView<AutoAimTfGraph> tf_view;
  TableBus::ReadOnly table;
  auto_aim::TrackParams track_params;
  std::uint64_t generation = ~std::uint64_t{0};
  /// TooNew 等待重试上限（毫秒）；默认 0 表示不等待直接失败跳过。
  int tf_too_new_wait_ms = 0;
  Eigen::Matrix3d last_R_gimbal2world = Eigen::Matrix3d::Identity();
  bool has_last_pose = false;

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
    tf_view.init(this->parent().parent());
    track_params = assemble_track(table.value());
    generation = table.value().generation();
    solver = std::make_unique<auto_aim::Solver>(track_params);
    tracker = std::make_unique<auto_aim::Tracker>(track_params, *solver);
  }

  /// 用图像时刻的云台姿态解算并跟踪。没有姿态时只回传本帧装甲板。
  /// 严禁重新打戳，只使用 `frame.ref.timestamp`。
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
    has_last_pose = false;

    const auto ts = to_ts(frame.ref.timestamp);
    auto tf_res = tf_view.template lookup<GimbalFrame, WorldFrame>(ts);
    for (int i = 0; i < tf_too_new_wait_ms && tf_res.status == tact::tf::TfStatus::TooNew; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      tf_res = tf_view.template lookup<GimbalFrame, WorldFrame>(ts);
    }
    if (!tf_res) {
      return out;
    }
    last_R_gimbal2world = tf_res.value.rotation.toRotationMatrix();
    has_last_pose = true;
    solver->set_R_gimbal2world(last_R_gimbal2world);
    auto targets = Policy::track(samples, *tracker, out.armors, frame.ref.timestamp);
    if (!targets.empty()) {
      out.target = targets.front();
    }
    return out;
  }
};

}  // namespace modules
