#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include "methods/pixel_auto_aim/camera_model.hpp"
#include "methods/pixel_auto_aim/multi_tracker.hpp"
#include "modules/memory/serial_samples.hpp"
#include "modules/pixel_auto_aim/params.hpp"
#include "modules/pixel_auto_aim/topics.hpp"
#include "modules/topics.hpp"
#include "modules/tracker_telemetry.hpp"

#ifdef AUTO_AIM_WITH_OMNISCOPE
#include <nlohmann/json.hpp>
#include <omniscope/omniscope.hpp>

#include "methods/tracker/kalman_markers.hpp"
#endif

namespace modules
{

struct PixelArmorTracker;

/// 纯 2D 像素域 EKF 跟踪过程：消费 PixelArmorFrame + 图像时刻 IMU 四元数，输出标准 TrackFrame。
struct PixelTrackingProcess : tact::Process<PixelArmorTracker>
{
  using Base = tact::Process<PixelArmorTracker>;

  std::unique_ptr<pixel_auto_aim::PixelCameraModel> cam;
  std::unique_ptr<pixel_auto_aim::PixelMultiTracker> multi_tracker;

  SerialSamples samples;
  tact::ParamReader params;
  PixelAutoAimParams cfg;
  std::uint64_t generation = ~std::uint64_t{0};

  explicit PixelTrackingProcess(PixelArmorTracker & parent) : Base(parent) {}

  void init() override
  {
    this->InitBus(samples.gimbal);
    this->InitBus(samples.reference);
    this->initParam(params);
    cfg = assemble_pixel_auto_aim(params.value());
    generation = params.value().generation();
    cam = std::make_unique<pixel_auto_aim::PixelCameraModel>(cfg.calib);
    multi_tracker = std::make_unique<pixel_auto_aim::PixelMultiTracker>(cfg.tracker);
  }

  TrackFrame apply(const PixelArmorFrame & frame, const std::optional<io::GimbalState> & pose)
  {
    if (params.value().advanced(generation)) {
      cfg = assemble_pixel_auto_aim(params.value());
      cam->apply_calibration(cfg.calib);
      multi_tracker->set_config(cfg.tracker);
    }

    TrackFrame out;
    out.armors = frame.raw_armors;
    if (!pose) {
      return out;
    }

    cam->set_imu_quaternion(pose->q);

    bool lock_intent = false;
    if (const auto * latest_rs = samples.reference.latest()) {
      lock_intent = latest_rs->right_down;
    }

    auto res = multi_tracker->step(
      frame.armors, frame.lightbars, frame.image.timestamp, *cam, lock_intent);
    out.target = std::move(res.target);
#ifdef AUTO_AIM_WITH_OMNISCOPE
    nlohmann::json plot_data;
    nlohmann::json cache_data;
    plot_data["camera_fps"] = frame.image.fps;
    plot_data["detect_fps"] = frame.detect_fps;
    plot_data["armor_num"] = static_cast<int>(out.armors.size());
    if (out.target.has_value()) {
      append_ekf_plot(plot_data, *out.target);
      append_ekf_cache(cache_data, *out.target);
      omniscope::plot_markers(tools::viz::kalman_markers(*out.target));
    } else {
      plot_data["target_yaw_vel"] = 0.0;
    }
    omniscope::plot(plot_data);
    if (!cache_data.empty()) {
      omniscope::cache(cache_data);
    }
#endif
    return out;
  }

  TrackFrame apply(const PixelArmorFrame & frame)
  {
    return apply(frame, samples.at(frame.image.timestamp));
  }
};

}  // namespace modules
