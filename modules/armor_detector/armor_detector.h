#pragma once

#include <chrono>
#include <utility>

#include "modules/armor_detector/pnp/process.hpp"
#include "modules/armor_detector/post/process.hpp"
#include "modules/armor_detector/yolo/process.hpp"
#include "modules/detector/frame.hpp"
#include "modules/tact.hpp"

namespace modules
{

/// 新图像触发：同线程先推理再后处理再 PnP，把装甲板帧交给跟踪。
/// 支持自定义输入 Topic（默认 `"RawImage"`，多管线路由时可传 `"ArmorImage"`）。
template <tact::FixedString InTopic = "RawImage">
struct ArmorDetector
: tact::Module<
    Host, tact::Listen<InTopic>, tact::InPort<ImageFrame, InTopic>,
    tact::OutPort<ArmorFrame, "ArmorObservations">>
{
  using Base = tact::Module<
    Host, tact::Listen<InTopic>, tact::InPort<ImageFrame, InTopic>,
    tact::OutPort<ArmorFrame, "ArmorObservations">>;

  ArmorYOLOProcess<ArmorDetector> yolo;
  ArmorPostProcess<ArmorDetector> post;
  ArmorPnpProcess<ArmorDetector> pnp;

  /// @param parent 装配根
  explicit ArmorDetector(Host & parent) : Base(parent), yolo(*this), post(*this), pnp(*this) {}

  void run() override
  {
    const ImageFrame * frame = this->template get<InTopic>();
    if (frame == nullptr) {
      return;
    }
    auto raw = yolo.apply(frame->img);
    ArmorFrame out;
    out.image = *frame;
    out.armors = pnp.apply(post.apply(yolo.model.get(), std::move(raw), frame->id));
    out.detect_fps = update_detect_fps();
    this->template send<"ArmorObservations">(std::move(out));
  }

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
