#ifndef MODULES_CAMERA_CAMERA_MODULE_HPP
#define MODULES_CAMERA_CAMERA_MODULE_HPP

#include <chrono>
#include <cstdint>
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
#include "tact/core/data/timestamp.hpp"

namespace modules
{

/// 相机 Device。自有线程反复调 `run()`：将原图写入 GSM，并通过 Port 发送轻量 `FrameRef`。
/// 唯一图像物理时间戳事件源：下游模块严禁重新打戳。
template <typename App>
struct CameraDevice : tact::Device<App, tact::OutPort<FrameRef, CamToDet>>
{
  using Base = tact::Device<App, tact::OutPort<FrameRef, CamToDet>>;
  using typename Base::GlobalAccess;
  using typename Base::Port;
  using TableBus = tact::GlobalBus<ParamTable, ParamTableTopic>;
  using ImageBus = tact::GlobalBus<ImageFrame, ImageFrameTopic>;

  TableBus::ReadOnly table_;
  ImageBus::WriteOnly image_bus_;
  uint64_t next_id = 0;

  /// @param parent 装配根
  explicit CameraDevice(App & parent) : Base(parent) {}
  CameraDevice(const CameraDevice &) = delete;
  CameraDevice & operator=(const CameraDevice &) = delete;
  ~CameraDevice() { request_stop(); }

  void init() override
  {
    CREATE_GLOBAL_BUS(table_);
    image_bus_ = this->GlobalAccess::template CreateGlobalBus<ImageFrame, ImageFrameTopic>();
#if defined(AUTO_AIM_RUNTIME) && defined(AUTO_AIM_WITH_IO)
    // 只在运行目标打开外设，结构导出和离线测试仍完成参数绑定。
    impl_ = std::make_unique<io::Camera>(assemble_camera(table_.value()));
    worker_ = std::thread([this] {
      while (!this->stopping()) run();
    });
#endif
  }

  /// 一拍：读图写 GSM 并发送轻量 FrameRef 给检测。
  void run() override
  {
#ifdef AUTO_AIM_WITH_IO
    if (impl_ == nullptr) {
      return;
    }
    ImageFrame frame;
    frame.id = next_id++;
    impl_->read(frame.img, frame.timestamp);
    if (this->stopping()) return;
    const double fps = update_fps(frame.timestamp);
    const FrameRef ref{frame.id, frame.timestamp, fps};
    image_bus_.put(tact::to_ts(frame.timestamp), std::move(frame));
    this->Port::template send<CamToDet>(ref);
#endif
  }

  /// 测试用：直接写入 GSM 并往端口塞轻量 FrameRef，不经过硬件。
  void inject(ImageFrame frame)
  {
    if (frame.id == 0) {
      frame.id = ++next_id;
    }
    const FrameRef ref{frame.id, frame.timestamp, update_fps(frame.timestamp)};
    if (image_bus_.valid()) {
      image_bus_.put(tact::to_ts(frame.timestamp), std::move(frame));
    }
    this->Port::template send<CamToDet>(ref);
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

#endif  // MODULES_CAMERA_CAMERA_MODULE_HPP
