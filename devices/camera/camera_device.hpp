#ifndef DEVICES_CAMERA_CAMERA_DEVICE_HPP
#define DEVICES_CAMERA_CAMERA_DEVICE_HPP

#include <chrono>
#include <memory>
#include <mutex>
#include <thread>

#ifdef AUTO_AIM_WITH_IO
#include "Driver/hikCamera/camera.hpp"
#endif
#include "modules/camera/frame.hpp"
#include "modules/memory/image_frame_memory.hpp"
#include "modules/params/assemble.hpp"
#include "modules/tact.hpp"
#include "modules/uart/topics.hpp"

namespace modules
{

/// 相机 Device。自有线程反复调 `run()`：读一帧写 GSM 并 `send`，不等检测。
struct CameraDevice : tact::Device<Host, tact::OutPort<ImageFrame, "RawImage">>
{
  using Base = tact::Device<Host, tact::OutPort<ImageFrame, "RawImage">>;

  tact::ParamReader params_;
  tact::GlobalWrite<ImageFrame, "ImageFrame"> image_bus_;
  int next_id = 0;

  /// @param parent 装配根
  explicit CameraDevice(Host & parent) : Base(parent) {}
  CameraDevice(const CameraDevice &) = delete;
  CameraDevice & operator=(const CameraDevice &) = delete;
  ~CameraDevice() { request_stop(); }

  void init() override
  {
    this->initParam(params_);
    this->InitBus(image_bus_);
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    // 只在运行目标打开外设，结构导出和离线测试仍完成参数绑定。
    impl_ = std::make_unique<io::Camera>(assemble_camera(params_.value()));
    worker_ = std::thread([this] {
      while (!this->stopping()) run();
    });
#endif
  }

  /// 一拍：读图写 GSM 并覆盖发给检测。
  void run() override
  {
#ifdef AUTO_AIM_WITH_IO
    if (impl_ == nullptr) {
      return;
    }
    ImageFrame frame;
    frame.id = ++next_id;
    impl_->read(frame.img, frame.timestamp);
    if (this->stopping()) return;
    frame.fps = update_fps(frame.timestamp);
    if (image_bus_.bound()) {
      image_bus_.put(to_ts(frame.timestamp), frame);
    }
    this->template send<"RawImage">(std::move(frame));
#endif
  }

  /// 测试用：直接写 GSM 并往端口塞一帧，不经过硬件。
  void inject(ImageFrame frame)
  {
    if (frame.id == 0) {
      frame.id = ++next_id;
    }
    if (frame.fps <= 0.0) {
      frame.fps = update_fps(frame.timestamp);
    }
    if (image_bus_.bound()) {
      image_bus_.put(to_ts(frame.timestamp), frame);
    }
    this->template send<"RawImage">(std::move(frame));
  }

  void request_stop() override
  {
    tact::IPlugin::request_stop();
    std::lock_guard<std::mutex> lock(join_mu_);
    if (worker_.joinable()) {
#ifdef AUTO_AIM_WITH_IO
      impl_->cancel_read();
#endif
      worker_.join();
    }
  }

private:
  double update_fps(std::chrono::steady_clock::time_point ts)
  {
    if (has_last_ts_) {
      const double dt = std::chrono::duration<double>(ts - last_ts_).count();
      if (dt > 1e-6) {
        const double inst = 1.0 / dt;
        fps_ema_ = (fps_ema_ <= 0.0) ? inst : (0.9 * fps_ema_ + 0.1 * inst);
      }
    }
    last_ts_ = ts;
    has_last_ts_ = true;
    return fps_ema_;
  }

#ifdef AUTO_AIM_WITH_IO
  std::unique_ptr<io::Camera> impl_;
#endif
  std::chrono::steady_clock::time_point last_ts_{};
  bool has_last_ts_ = false;
  double fps_ema_ = 0.0;
  std::mutex join_mu_;
  std::thread worker_;
};

}  // namespace modules

#endif  // DEVICES_CAMERA_CAMERA_DEVICE_HPP
