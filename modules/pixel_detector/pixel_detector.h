#pragma once

#include <chrono>

#include "modules/camera/frame.hpp"
#include "modules/pixel_auto_aim/topics.hpp"
#include "modules/pixel_detector/post/process.hpp"
#include "modules/pixel_detector/preprocess/process.hpp"
#include "modules/pixel_detector/yolo/process.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 【待测试】纯 2D 像素域检测模块：YOLO + Post + PixelFrontendProcess（无逐帧 PnP）。
struct PixelArmorDetector : tact::Module<
                              Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
                              tact::OutPort<PixelArmorFrame, "PixelArmorObservations">>
{
  using Base = tact::Module<
    Host, tact::Listen<"RawImage">, tact::InPort<ImageFrame, "RawImage">,
    tact::OutPort<PixelArmorFrame, "PixelArmorObservations">>;

  PixelArmorYOLOProcess yolo;
  PixelArmorPostProcess post;
  PixelFrontendProcess frontend;

  explicit PixelArmorDetector(Host & parent)
  : Base(parent), yolo(*this), post(*this), frontend(*this)
  {
  }

  void run() override;

private:
  double update_detect_fps()
  {
    const auto now = std::chrono::steady_clock::now();
    if (has_last_detect_ts_) {
      const double dt = std::chrono::duration<double>(now - last_detect_ts_).count();
      if (dt > 1e-6) {
        const double inst = 1.0 / dt;
        detect_fps_ema_ = (detect_fps_ema_ <= 0.0) ? inst : (0.9 * detect_fps_ema_ + 0.1 * inst);
      }
    }
    last_detect_ts_ = now;
    has_last_detect_ts_ = true;
    return detect_fps_ema_;
  }

  std::chrono::steady_clock::time_point last_detect_ts_{};
  bool has_last_detect_ts_ = false;
  double detect_fps_ema_ = 0.0;
};

}  // namespace modules
